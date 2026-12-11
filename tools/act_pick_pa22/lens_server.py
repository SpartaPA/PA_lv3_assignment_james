"""Serve Lens-0 box detection over stdin/stdout JSON lines."""

import argparse
from contextlib import redirect_stdout
import json
import math
import os
from pathlib import Path
import re
import sys
from tempfile import TemporaryFile
import time
import traceback

import numpy as np

LENS_ROOT = Path(os.environ.get("LENS_ROOT", os.path.expanduser("~/waffle_ex/lens0_test")))
LENS_WEIGHTS = Path(os.environ.get("LENS_WEIGHTS", str(LENS_ROOT / "weights")))
LENS_REPO = Path(os.environ.get("LENS_REPO", str(LENS_ROOT / "xiaomi-lens-0")))
# 2026-12-07: $MASK_AXIS_TOOLS, else mask_axis.py beside this file (team repo), else pa22 laptop layout
MASK_AXIS_TOOLS = os.environ.get("MASK_AXIS_TOOLS") or (
    str(Path(__file__).resolve().parent) if (Path(__file__).resolve().parent / "mask_axis.py").is_file()
    else os.path.expanduser("~/waffle_ex/recycle_vla/tools"))
sys.path.insert(0, MASK_AXIS_TOOLS)

from mask_axis import H, INVALID_AXIS, MIN_PX, W, mask_to_axis


def select_closest_box_index(boxes):
    """Return index of the box lowest in the image (largest y2, closest to the robot)."""
    if not boxes:
        return None
    return max(range(len(boxes)), key=lambda i: (float(boxes[i][3]), float(boxes[i][1])))


def parse_verify_class(answer):
    match = re.search(r"\b(can|cans|bottles?|pet|cartons?|carton|paper)\b", answer, re.IGNORECASE)
    if match is None:
        return None
    label = match.group().lower()
    return {"cans": "can", "bottle": "pet", "bottles": "pet",
            "paper": "carton", "cartons": "carton"}.get(label, label)


def _forward_restored(lm, had, prev):
    return ("forward" in lm.__dict__) == had and (
        not had or lm.__dict__["forward"] is prev
    )


def install_graph(model, enable_fn):
    lm = model.model.language_model
    had = "forward" in lm.__dict__
    prev = lm.__dict__.get("forward")
    try:
        return enable_fn(model), had, prev
    except Exception as exc:
        try:
            if had:
                lm.forward = prev
            else:
                lm.__dict__.pop("forward", None)
            if not _forward_restored(lm, had, prev):
                raise RuntimeError("forward restoration verification failed")
        except Exception as restore_exc:
            raise RuntimeError("failed to restore forward after Graph installation") from restore_exc
        print(f"LENS_GRAPH_DISABLED {exc!r}", file=sys.stderr, flush=True)
        return None, had, prev


def restore_eager(handle, lm, had, prev, disable_fn, sync_fn):
    try:
        disable_fn(handle)
        sync_fn()
        return _forward_restored(lm, had, prev)
    except Exception:
        return False


def load_detector():
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    sys.path[:0] = [str(LENS_REPO)]

    import torch
    from PIL import Image, ImageDraw
    from transformers import AutoProcessor
    from infer import (
        MASK_TOKEN, build_inputs, generate_completion, parse_answer_bboxes,
        run_forward, split_answer_content,
    )
    from transformers import BitsAndBytesConfig
    from xiaomi_lens.model.modeling_xiaomi_lens import XiaomiLensQwen3_5ForConditionalGeneration

    weights = LENS_WEIGHTS
    device = torch.device("cuda:0")
    model = XiaomiLensQwen3_5ForConditionalGeneration.from_pretrained(
        str(weights), dtype=torch.bfloat16, attn_implementation="sdpa", local_files_only=True,
        device_map={"": 0},
        quantization_config=BitsAndBytesConfig(
            load_in_4bit=True, bnb_4bit_quant_type="nf4", bnb_4bit_use_double_quant=True,
            bnb_4bit_compute_dtype=torch.bfloat16,
            llm_int8_skip_modules=["model.visual", "mask_decoder", "lm_head"]),
    ).eval()  # same NF4 setup as lens0_test.load_model(weights, "nf4")
    graph = None
    if os.environ.get("LENS_CUDA_GRAPH") == "1":
        from cuda_graph_patch import disable_cuda_graph, enable_cuda_graph

        try:
            graph, had_forward, prev_forward = install_graph(model, enable_cuda_graph)
        except RuntimeError as exc:
            print(f"LENS_GRAPH_DISABLED {exc!r}", file=sys.stderr, flush=True)
            raise

    processor = AutoProcessor.from_pretrained(str(weights), local_files_only=True)
    template = processor.apply_chat_template
    mask_id = processor.tokenizer.convert_tokens_to_ids(MASK_TOKEN)

    def classify(image, box):
        """상자를 잘라 can/bottle/carton/paper/other 중 무엇인지 다시 묻는다."""
        width, height = image.size
        x1, y1, x2, y2 = box
        dx, dy = (x2 - x1) * 0.15, (y2 - y1) * 0.15
        left, top = max(0, math.floor(x1 - dx)), max(0, math.floor(y1 - dy))
        right, bottom = min(width, math.ceil(x2 + dx)), min(height, math.ceil(y2 + dy))
        if left >= right or top >= bottom:
            return {"verify_class": None}
        start = time.perf_counter()
        with TemporaryFile(suffix=".jpg") as crop_file:
            image.crop((left, top, right, bottom)).save(crop_file, format="JPEG", quality=95)
            crop_file.seek(0)
            with Image.open(crop_file) as source:
                crop = source.convert("RGB")
        prompt = ("What is the main object in this image? Answer with exactly one word from: can, bottle, carton. "
                  "A can is a metal cylinder with a flat metal end and no neck or cap. "
                  "A bottle has a neck or cap, often with a printed wrap label; a bottle lying down "
                  "and seen from one end can look short like a can. "
                  "Use bottle for any plastic bottle, carton for drink cartons or paper packs. "
                  "Do not answer other or uncertain; if unclear, choose the visually closest of the three.")  # 12-11 병합: 세 종류 강제(papimon) + 눕힌 병·캔 구분 힌트(#124)
        processor.apply_chat_template = lambda *a, **kw: template(*a, **kw, enable_thinking=False)
        inputs, _ = build_inputs(processor, crop, prompt, device)
        _, answer, _ = generate_completion(model, processor, inputs, 8, mask_id)
        return {"verify_class": parse_verify_class(answer), "verify_answer": answer,
                "verify_s": time.perf_counter() - start}

    def detect_all(image_path):
        """한 번 물어 음료 용기 상자를 모두 찾고 상자마다 종류를 가린다 (종류별로 3번 묻지 않는다)."""
        with Image.open(image_path) as source:
            image = source.convert("RGB")
        width, height = image.size
        prompt = ("Find every object whose category is one of can, pet, carton on the floor. "
                  "For each box, choose exactly one category from can, pet, carton "
                  "and report its bbox. Ignore the robot gripper, other robots, cables and walls. "
                  "If there is none, answer exactly: none.")
        processor.apply_chat_template = lambda *a, **kw: template(*a, **kw, enable_thinking=False)
        start = time.perf_counter()
        inputs, _ = build_inputs(processor, image, prompt, device)
        _, raw, _ = generate_completion(model, processor, inputs, 256, mask_id)
        gen_s = time.perf_counter() - start
        objects = []
        for x1, y1, x2, y2 in parse_answer_bboxes(raw)[:6]:  # ponytail: 한 화면 6개까지
            box = [x1 * width / 1000, y1 * height / 1000, x2 * width / 1000, y2 * height / 1000]
            objects.append({"box": box, **classify(image, box)})
        return {"decision": "found" if objects else "none", "objects": objects,
                "boxes": [o["box"] for o in objects], "center": None, "gen_s": gen_s}

    def detect(image_path, command, think, mask=False, verify=False, floor_axis=False, carton_box=None):
        with Image.open(image_path) as source:
            image = source.convert("RGB")
        width, height = image.size
        if carton_box is not None:
            x0, y0, x1, y1 = carton_box
            dx, dy = (x1 - x0) * 0.5, (y1 - y0) * 0.5
            left, top = max(0, math.floor(x0 - dx)), max(0, math.floor(y0 - dy))
            right, bottom = min(width, math.ceil(x1 + dx)), min(height, math.ceil(y1 + dy))
            if left >= right or top >= bottom:
                return {"carton_class": "unknown"}
            crop = image.crop((left, top, right, bottom))
            ImageDraw.Draw(crop).rectangle((x0 - left, y0 - top, x1 - left, y1 - top), outline="red", width=2)
            prompt = ("Classify the object inside the red box using the surrounding image. "
                      "Answer exactly carton for a separate small milk or juice carton, "
                      "wall for a paper wall, cardboard panel, partition, or part of one, "
                      "or unknown if unclear or any other object.")
            processor.apply_chat_template = lambda *a, **kw: template(*a, **kw, enable_thinking=False)
            inputs, _ = build_inputs(processor, crop, prompt, device)
            _, raw, _ = generate_completion(model, processor, inputs, 16, mask_id)
            answer, _ = split_answer_content(raw)
            label = answer.strip().lower().rstrip(".")
            return {"carton_class": label if label in {"carton", "wall"} else "unknown"}
        prompt = (
            f'Find the object described by this instruction: "{command}". '
            + ("First think about which object in the image matches. " if think else "")
            + "If multiple objects match, pick the single closest one nearest to the bottom of the image "
            "(closest to the robot camera) and report only its bbox coordinates and mask. "
            "If exactly one object matches, report its bbox coordinates and mask. "
            "If no object matches, do not output any bbox or mask; answer exactly: none."
        )
        if floor_axis:
            prompt += (" After the bbox and mask of a match, add one tag: pose=lying if its long axis lies "
                       "on the floor, pose=upright if standing, or pose=unknown if unclear.")
        processor.apply_chat_template = lambda *a, **kw: template(*a, **kw, enable_thinking=think)
        torch.cuda.synchronize(device)
        start = time.perf_counter()
        inputs, _ = build_inputs(processor, image, prompt, device)
        completion_ids, raw, total_masks = generate_completion(model, processor, inputs, 512, mask_id)
        torch.cuda.synchronize(device)
        elapsed = time.perf_counter() - start

        answer, thought_mask_count = split_answer_content(raw)
        thought, separator, _ = raw.partition("</think>")
        raw_boxes = [
            [x1 * width / 1000, y1 * height / 1000,
             x2 * width / 1000, y2 * height / 1000]
            for x1, y1, x2, y2 in parse_answer_bboxes(raw)
        ]
        selected_idx = select_closest_box_index(raw_boxes)
        boxes = [raw_boxes[selected_idx]] if selected_idx is not None else []
        center = None
        if len(boxes) == 1:
            x1, y1, x2, y2 = boxes[0]
            center = [(x1 + x2) / 2, (y1 + y2) / 2]
        result = {
            "decision": "found" if center is not None else "none",
            "boxes": boxes, "center": center, "gen_s": elapsed,
            "answer": answer, "think": thought if separator else "",
        }
        if len(raw_boxes) > 1:
            result["multi_boxes"] = len(raw_boxes)
        if mask or floor_axis:
            result.update(mask_axis=INVALID_AXIS, mask_px=0, mask_path=None)
            pose_tags = re.findall(r"\bpose\s*=\s*(lying|upright|unknown)\b", answer, re.IGNORECASE)
            lying = len(pose_tags) == 1 and pose_tags[0].lower() == "lying"
            if (not floor_axis or lying) and total_masks > thought_mask_count:
                if graph is None:
                    pred_masks = run_forward(model, inputs, completion_ids, mask_id, device)
                else:
                    graph.lm.forward = graph.decoder.orig_forward
                    try:
                        pred_masks = run_forward(model, inputs, completion_ids, mask_id, device)
                    finally:
                        graph.lm.forward = graph.decoder
                answer_masks = pred_masks[:, thought_mask_count:]
                if answer_masks.shape[1]:
                    m_idx = selected_idx if (selected_idx is not None and selected_idx < answer_masks.shape[1]) else 0
                    canvas = (answer_masks[0, m_idx].sigmoid() >= 0.5).cpu().numpy()
                    resized = Image.fromarray(canvas).resize(image.size, Image.Resampling.NEAREST)
                    if resized.size != (W, H):
                        resized = resized.resize((W, H), Image.Resampling.NEAREST)
                    axis_mask = np.asarray(resized, dtype=bool)
                    result.update(mask_axis=mask_to_axis(axis_mask), mask_px=int(np.count_nonzero(axis_mask)))
                    mask_path = f"{image_path}.mask.png"
                    Image.fromarray(axis_mask.astype(np.uint8) * 255).save(mask_path)
                    result["mask_path"] = mask_path
        if verify:
            result["verify_class"] = None
            if len(boxes) == 1:
                result.update(classify(image, boxes[0]))
        return result

    def process(line):
        nonlocal graph
        fatal = False
        active_graph = graph

        def on_error(exc):
            nonlocal graph, fatal
            if restore_eager(graph, graph.lm, had_forward, prev_forward,
                             disable_cuda_graph, lambda: torch.cuda.synchronize(device)):
                graph = None
                print(f"LENS_GRAPH_FALLBACK {exc!r}", file=sys.stderr, flush=True)
                return handle(detect, line)
            fatal = True
            return None

        result = handle(detect, line, on_error if active_graph is not None else None)
        if active_graph is not None:
            print(f"LENS_GRAPH_STATS {json.dumps(active_graph.stats)}", file=sys.stderr, flush=True)
        return result, fatal

    detect.all = detect_all
    try:
        from transformers.models.qwen3_5 import modeling_qwen3_5

        kernels = {name: getattr(modeling_qwen3_5, name, None) is not None for name in (
            "chunk_gated_delta_rule", "fused_recurrent_gated_delta_rule",
            "causal_conv1d_fn", "causal_conv1d_update",
        )}
    except Exception:
        kernels = "unknown"
    print(f"LENS_FAST kernels_available={kernels} graph={'on' if graph is not None else 'off'}",
          file=sys.stderr, flush=True)
    return process


def handle(detect, line, on_error=None):
    mask = False
    verify = False
    floor_axis = False
    try:
        request = json.loads(line)
        if request.get("all") is True:
            return detect.all(request["image"])
        mask = request.get("mask") is True
        verify = request.get("verify") is True
        floor_axis = request.get("floor_axis") is True
        image, command, think = request["image"], request["command"], request["think"]
        if not isinstance(image, str) or not isinstance(command, str) or not isinstance(think, bool):
            raise ValueError("expected image and command strings and a think boolean")
        options = {}
        if mask:
            options["mask"] = True
        if verify:
            options["verify"] = True
        if floor_axis:
            options["floor_axis"] = True
        if "carton_box" in request:
            box = request["carton_box"]
            if (not isinstance(box, list) or len(box) != 4
                    or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in box)
                    or box[0] >= box[2] or box[1] >= box[3]):
                return {"carton_class": "unknown"}
            options["carton_box"] = box
        return detect(image, command, think, **options)
    except Exception as exc:
        traceback.print_exc(file=sys.stderr)
        if on_error is not None:
            retry = on_error(exc)
            if retry is not None:
                return retry
        result = {
            "decision": "error", "boxes": [], "center": None, "gen_s": 0.0,
            "answer": "", "think": "",
        }
        if mask or floor_axis:
            result.update(mask_axis=INVALID_AXIS, mask_px=0, mask_path=None)
        if verify:
            result["verify_class"] = None
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--selftest", nargs=2, metavar=("PNG", "COMMAND"))
    args = parser.parse_args()

    # Keep the protocol separate even from native libraries writing to fd 1.
    with os.fdopen(os.dup(sys.stdout.fileno()), "w", encoding="utf-8") as protocol:
        sys.stdout.flush()
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        with redirect_stdout(sys.stderr):
            process = load_detector()
            if args.selftest:
                image, command = args.selftest
                line = json.dumps({"image": image, "command": command, "think": True})
                result, fatal = process(line)
                print(json.dumps(result, ensure_ascii=False), file=protocol, flush=True)
                if fatal:
                    return 1
                return int(result["decision"] == "error")

            print('{"ready":true}', file=protocol, flush=True)
            for line in sys.stdin:
                result, fatal = process(line)
                print(json.dumps(result, ensure_ascii=False), file=protocol, flush=True)
                if fatal:
                    return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
