"""Serve Lens-0 box detection over stdin/stdout JSON lines."""

import argparse
from contextlib import redirect_stdout
import json
import os
from pathlib import Path
import sys
import time
import traceback

LENS_ROOT = Path(os.environ.get("LENS_ROOT", os.path.expanduser("~/waffle_ex/lens0_test")))
LENS_WEIGHTS = Path(os.environ.get("LENS_WEIGHTS", str(LENS_ROOT / "weights")))
LENS_REPO = Path(os.environ.get("LENS_REPO", str(LENS_ROOT / "xiaomi-lens-0")))


def load_detector():
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    sys.path[:0] = [str(LENS_REPO)]

    import torch
    from PIL import Image
    from transformers import AutoProcessor
    from infer import (
        MASK_TOKEN, build_inputs, generate_completion, parse_answer_bboxes,
        split_answer_content,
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
    processor = AutoProcessor.from_pretrained(str(weights), local_files_only=True)
    template = processor.apply_chat_template
    mask_id = processor.tokenizer.convert_tokens_to_ids(MASK_TOKEN)

    def detect(image_path, command, think):
        with Image.open(image_path) as source:
            image = source.convert("RGB")
        width, height = image.size
        prompt = (
            f'Find the object described by this instruction: "{command}". '
            + ("First think about which object in the image matches. " if think else "")
            + "If exactly one object matches, report its bbox coordinates and mask. "
            "If no object matches, do not output any bbox or mask; answer exactly: none."
        )
        processor.apply_chat_template = lambda *a, **kw: template(*a, **kw, enable_thinking=think)
        torch.cuda.synchronize(device)
        start = time.perf_counter()
        inputs, _ = build_inputs(processor, image, prompt, device)
        _, raw, _ = generate_completion(model, processor, inputs, 512, mask_id)
        torch.cuda.synchronize(device)
        elapsed = time.perf_counter() - start

        answer, _ = split_answer_content(raw)
        thought, separator, _ = raw.partition("</think>")
        boxes = [
            [x1 * width / 1000, y1 * height / 1000,
             x2 * width / 1000, y2 * height / 1000]
            for x1, y1, x2, y2 in parse_answer_bboxes(raw)
        ]
        center = None
        if len(boxes) == 1:
            x1, y1, x2, y2 = boxes[0]
            center = [(x1 + x2) / 2, (y1 + y2) / 2]
        return {
            "decision": "found" if center is not None else "ambiguous" if boxes else "none",
            "boxes": boxes, "center": center, "gen_s": elapsed,
            "answer": answer, "think": thought if separator else "",
        }

    return detect


def handle(detect, line):
    try:
        request = json.loads(line)
        image, command, think = request["image"], request["command"], request["think"]
        if not isinstance(image, str) or not isinstance(command, str) or not isinstance(think, bool):
            raise ValueError("expected image and command strings and a think boolean")
        return detect(image, command, think)
    except Exception:
        traceback.print_exc(file=sys.stderr)
        return {
            "decision": "error", "boxes": [], "center": None, "gen_s": 0.0,
            "answer": "", "think": "",
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--selftest", nargs=2, metavar=("PNG", "COMMAND"))
    args = parser.parse_args()

    # Keep the protocol separate even from native libraries writing to fd 1.
    with os.fdopen(os.dup(sys.stdout.fileno()), "w", encoding="utf-8") as protocol:
        sys.stdout.flush()
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        with redirect_stdout(sys.stderr):
            detect = load_detector()
            if args.selftest:
                image, command = args.selftest
                line = json.dumps({"image": image, "command": command, "think": True})
                result = handle(detect, line)
                print(json.dumps(result, ensure_ascii=False), file=protocol, flush=True)
                return int(result["decision"] == "error")

            print('{"ready":true}', file=protocol, flush=True)
            for line in sys.stdin:
                result = handle(detect, line)
                print(json.dumps(result, ensure_ascii=False), file=protocol, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
