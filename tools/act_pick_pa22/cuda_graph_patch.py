# Source: lens0_test/cuda_graph_patch.py (2026-12-10).
"""Lens-0 NF4 piecewise CUDA Graph decode (opt-in monkeypatch).

Moved from cuda_graph_bench.py (verified 2026-12-02: same text, decode
24.21 -> 19.57 ms/token on a 92-token frame). GraphDecoder and helpers are
copied unchanged; only enable/disable helpers are added.

    from cuda_graph_patch import enable_cuda_graph, disable_cuda_graph
    handle = enable_cuda_graph(model)   # after load_model(...)
    ...
    disable_cuda_graph(handle)          # restore original forward

Only batch-1, 1-token decode steps use the graphs; prefill, batched generate,
forward passes with full sequences, etc. go to the original forward.
"""
import torch


class _CopyList(list):
    """List whose item assignment copies into the existing fixed tensor."""

    def __setitem__(self, idx, value):
        dst = list.__getitem__(self, idx)
        if dst is None or value is None or dst is value:
            list.__setitem__(self, idx, value)
            return
        if dst.dtype != value.dtype or dst.shape != value.shape:
            raise RuntimeError(
                f"state mismatch layer {idx}: buf {dst.dtype}{tuple(dst.shape)} "
                f"new {value.dtype}{tuple(value.shape)}"
            )
        dst.copy_(value)


class _StaticLinCache:
    """Minimal cache seen by Gated-DeltaNet layers inside the graphs."""

    has_previous_state = True

    def __init__(self, n_layers):
        self.conv_states = [None] * n_layers
        self.recurrent_states = _CopyList([None] * n_layers)


class GraphDecoder:
    def __init__(self, lm):
        from transformers.masking_utils import create_causal_mask
        from transformers.models.qwen3_5 import modeling_qwen3_5 as mq

        self.lm = lm
        self.cfg = lm.config
        self.orig_forward = lm.forward
        self.create_causal_mask = create_causal_mask
        self.apply_rope = mq.apply_rotary_pos_emb
        self.ModelOutput = mq.Qwen3_5ModelOutputWithPast
        self.ALL_ATTN = mq.ALL_ATTENTION_FUNCTIONS
        self.eager_attn = mq.eager_attention_forward
        n = self.cfg.num_hidden_layers
        self.layers = list(lm.layers[:n])
        self.types = list(self.cfg.layer_types[:n])
        self.attn_idx = [i for i, t in enumerate(self.types) if t == "full_attention"]
        self.lin_idx = [i for i, t in enumerate(self.types) if t == "linear_attention"]
        self.lin_cache = _StaticLinCache(n)
        self.graphs = None
        self.synced_cache = None
        self.stats = {"eager_calls": 0, "graph_steps": 0, "captures": 0}
        self.first_kwargs = None

    # ---------- graph segments ----------
    def _attn_first_half(self, li, h, d, j):
        layer = self.layers[li]
        attn = layer.self_attn
        residual = h
        x = layer.input_layernorm(h)
        input_shape = x.shape[:-1]
        hidden_shape = (*input_shape, -1, attn.head_dim)
        q, gate = torch.chunk(
            attn.q_proj(x).view(*input_shape, -1, attn.head_dim * 2), 2, dim=-1
        )
        gate = gate.reshape(*input_shape, -1)
        q = attn.q_norm(q.view(hidden_shape)).transpose(1, 2)
        k = attn.k_norm(attn.k_proj(x).view(hidden_shape)).transpose(1, 2)
        v = attn.v_proj(x).view(hidden_shape).transpose(1, 2)
        cos, sin = d["pe"]
        q, k = self.apply_rope(q, k, cos, sin)
        d[f"res{j}"], d[f"gate{j}"], d[f"q{j}"], d[f"k{j}"], d[f"v{j}"] = residual, gate, q, k, v

    def _attn_second_half(self, li, d, j):
        layer = self.layers[li]
        a = self.s_attn[j] * torch.sigmoid(d[f"gate{j}"])
        a = layer.self_attn.o_proj(a)
        h = d[f"res{j}"] + a
        residual = h
        h = layer.post_attention_layernorm(h)
        h = layer.mlp(h)
        return residual + h

    def _linear_layer(self, li, h, d):
        return self.layers[li](
            h,
            position_embeddings=d["pe"],
            attention_mask=None,
            position_ids=None,
            past_key_values=self.lin_cache,
            use_cache=True,
        )

    def _make_segments(self):
        segs = []
        bounds = [-1] + self.attn_idx  # segment s runs layers (bounds[s], next attn]
        n = len(self.layers)

        def seg_fn(s):
            def fn():
                d = self.d
                if s == 0:
                    d["pe"] = self.lm.rotary_emb(self.s_embeds, self.s_pos)
                    h = self.s_embeds
                else:
                    h = self._attn_second_half(bounds[s], d, s - 1)
                start = bounds[s] + 1
                stop = self.attn_idx[s] if s < len(self.attn_idx) else n
                for li in range(start, stop):
                    assert self.types[li] == "linear_attention"
                    h = self._linear_layer(li, h, d)
                if s < len(self.attn_idx):
                    self._attn_first_half(self.attn_idx[s], h, d, s)
                else:
                    d["out"] = self.lm.norm(h)
            return fn

        for s in range(len(self.attn_idx) + 1):
            segs.append(seg_fn(s))
        return segs

    # ---------- setup ----------
    def _alloc(self, cache, inputs_embeds):
        for li in self.lin_idx:
            self.lin_cache.conv_states[li] = cache.conv_states[li].clone()
            list.__setitem__(self.lin_cache.recurrent_states, li, cache.recurrent_states[li].clone())
        self.s_embeds = torch.empty_like(inputs_embeds)
        self.s_pos = torch.zeros((3, 1, 1), dtype=torch.long, device=inputs_embeds.device)
        a0 = self.layers[self.attn_idx[0]].self_attn
        width = self.cfg.num_attention_heads * a0.head_dim
        self.s_attn = [
            torch.zeros((1, 1, width), dtype=inputs_embeds.dtype, device=inputs_embeds.device)
            for _ in self.attn_idx
        ]
        self.d = {}

    def _capture(self):
        segs = self._make_segments()
        saved_conv = {li: self.lin_cache.conv_states[li].clone() for li in self.lin_idx}
        saved_rec = {li: list.__getitem__(self.lin_cache.recurrent_states, li).clone() for li in self.lin_idx}
        side = torch.cuda.Stream()
        side.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(side):
            for _ in range(3):
                for fn in segs:
                    fn()
        torch.cuda.current_stream().wait_stream(side)
        for li in self.lin_idx:
            self.lin_cache.conv_states[li].copy_(saved_conv[li])
            list.__getitem__(self.lin_cache.recurrent_states, li).copy_(saved_rec[li])
        torch.cuda.synchronize()
        pool = torch.cuda.graph_pool_handle()
        graphs = []
        for fn in segs:
            g = torch.cuda.CUDAGraph()
            with torch.cuda.graph(g, pool=pool):
                fn()
            graphs.append(g)
        torch.cuda.synchronize()
        self.graphs = graphs
        self.stats["captures"] += 1

    # ---------- patched forward ----------
    def __call__(
        self,
        input_ids=None,
        attention_mask=None,
        position_ids=None,
        past_key_values=None,
        inputs_embeds=None,
        use_cache=None,
        output_attentions=None,
        output_hidden_states=None,
        return_dict=None,
        **kwargs,
    ):
        cache = past_key_values
        decode = (
            input_ids is None
            and inputs_embeds is not None
            and tuple(inputs_embeds.shape[:2]) == (1, 1)
            and cache is not None
            and getattr(cache, "has_previous_state", False)
            and not output_attentions
            and not output_hidden_states
            and not kwargs
        )
        if not decode:
            self.stats["eager_calls"] += 1
            if inputs_embeds is not None and inputs_embeds.shape[1] == 1 and self.first_kwargs is None:
                self.first_kwargs = sorted(kwargs)
            return self.orig_forward(
                input_ids=input_ids,
                attention_mask=attention_mask,
                position_ids=position_ids,
                past_key_values=past_key_values,
                inputs_embeds=inputs_embeds,
                use_cache=use_cache,
                output_attentions=output_attentions,
                output_hidden_states=output_hidden_states,
                return_dict=return_dict,
                **kwargs,
            )
        return self._decode(attention_mask, position_ids, cache, inputs_embeds, use_cache)

    def _decode(self, attention_mask, position_ids, cache, inputs_embeds, use_cache):
        # Same position_ids handling as Qwen3_5TextModel.forward
        if position_ids is None:
            past = cache.get_seq_length()
            position_ids = torch.arange(1, device=inputs_embeds.device) + past
            position_ids = position_ids.view(1, 1, -1).expand(4, 1, -1)
        elif position_ids.ndim == 2:
            position_ids = position_ids[None, ...].expand(4, position_ids.shape[0], -1)
        if position_ids.ndim == 3 and position_ids.shape[0] == 4:
            text_pos = position_ids[0]
            position_ids = position_ids[1:]
        else:
            text_pos = None
        causal_mask = self.create_causal_mask(
            config=self.cfg,
            inputs_embeds=inputs_embeds,
            attention_mask=attention_mask,
            past_key_values=cache,
            position_ids=text_pos,
        )
        if self.lm._update_linear_attn_mask(attention_mask, cache) is not None:
            raise RuntimeError("linear attention mask not None in decode")

        if self.graphs is None:
            self._alloc(cache, inputs_embeds)
        if cache is not self.synced_cache:
            for li in self.lin_idx:
                self.lin_cache.conv_states[li].copy_(cache.conv_states[li])
                list.__getitem__(self.lin_cache.recurrent_states, li).copy_(cache.recurrent_states[li])
                cache.conv_states[li] = self.lin_cache.conv_states[li]
                cache.recurrent_states[li] = list.__getitem__(self.lin_cache.recurrent_states, li)
            self.synced_cache = cache
        self.s_embeds.copy_(inputs_embeds)
        if tuple(position_ids.shape) != (3, 1, 1):
            raise RuntimeError(f"unexpected position_ids shape {tuple(position_ids.shape)}")
        self.s_pos.copy_(position_ids)
        if self.graphs is None:
            self._capture()

        d = self.d
        attn_fn = self.ALL_ATTN.get_interface(self.cfg._attn_implementation, self.eager_attn)
        for j, li in enumerate(self.attn_idx):
            self.graphs[j].replay()
            attn = self.layers[li].self_attn
            k_full, v_full = cache.update(d[f"k{j}"], d[f"v{j}"], li)
            out, _ = attn_fn(
                attn,
                d[f"q{j}"],
                k_full,
                v_full,
                causal_mask,
                dropout=0.0,
                scaling=attn.scaling,
                position_ids=text_pos,
                use_cache=use_cache,
            )
            out = out.reshape(1, 1, -1).contiguous()
            self.s_attn[j].copy_(out)
        self.graphs[-1].replay()
        self.stats["graph_steps"] += 1
        return self.ModelOutput(last_hidden_state=d["out"], past_key_values=cache)


class CudaGraphHandle:
    def __init__(self, lm, decoder, had_instance_forward, prev_forward):
        self.lm = lm
        self.decoder = decoder
        self.had_instance_forward = had_instance_forward
        self.prev_forward = prev_forward

    @property
    def stats(self):
        return self.decoder.stats


def enable_cuda_graph(model):
    """Install GraphDecoder on model.model.language_model. Returns a handle.

    Calling it again on the same model returns the existing handle.
    """
    existing = getattr(model, "_cuda_graph_handle", None)
    if existing is not None and existing.lm.__dict__.get("forward") is existing.decoder:
        return existing
    lm = model.model.language_model
    had = "forward" in lm.__dict__
    prev = lm.__dict__.get("forward")
    decoder = GraphDecoder(lm)
    lm.forward = decoder
    handle = CudaGraphHandle(lm, decoder, had, prev)
    model._cuda_graph_handle = handle
    return handle


def disable_cuda_graph(handle):
    """Restore the forward that was in place before enable_cuda_graph."""
    lm = handle.lm
    if lm.__dict__.get("forward") is handle.decoder:
        if handle.had_instance_forward:
            lm.forward = handle.prev_forward
        else:
            del lm.forward
    handle.decoder.graphs = None
    handle.decoder.synced_cache = None
