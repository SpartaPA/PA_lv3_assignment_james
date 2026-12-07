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


def parse_verify_class(answer):
    match = re.search(r"\b(can|cans|bottles?|pet|cartons?|paper|other)\b", answer, re.IGNORECASE)
    if match is None:
        return None
    label = match.group().lower()
    return {"cans": "can", "bottle": "pet", "bottles": "pet",
            "paper": "carton", "cartons": "carton"}.get(label, label)


def load_detector():
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    sys.path[:0] = [str(LENS_REPO)]

    import torch
    from PIL import Image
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
    processor = AutoProcessor.from_pretrained(str(weights), local_files_only=True)
    template = processor.apply_chat_template
    mask_id = processor.tokenizer.convert_tokens_to_ids(MASK_TOKEN)

    def detect(image_path, command, think, mask=False, verify=False):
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
        completion_ids, raw, total_masks = generate_completion(model, processor, inputs, 512, mask_id)
        torch.cuda.synchronize(device)
        elapsed = time.perf_counter() - start

        answer, thought_mask_count = split_answer_content(raw)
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
        result = {
            "decision": "found" if center is not None else "ambiguous" if boxes else "none",
            "boxes": boxes, "center": center, "gen_s": elapsed,
            "answer": answer, "think": thought if separator else "",
        }
        if mask:
            result.update(mask_axis=INVALID_AXIS, mask_px=0, mask_path=None)
            if total_masks > thought_mask_count:
                pred_masks = run_forward(model, inputs, completion_ids, mask_id, device)
                answer_masks = pred_masks[:, thought_mask_count:]
                if answer_masks.shape[1]:
                    canvas = (answer_masks[0, 0].sigmoid() >= 0.5).cpu().numpy()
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
                x1, y1, x2, y2 = boxes[0]
                dx, dy = (x2 - x1) * 0.15, (y2 - y1) * 0.15
                crop_box = (max(0, math.floor(x1 - dx)), max(0, math.floor(y1 - dy)),
                            min(width, math.ceil(x2 + dx)), min(height, math.ceil(y2 + dy)))
                left, top, right, bottom = crop_box
                if left < right and top < bottom:
                    torch.cuda.synchronize(device)
                    verify_start = time.perf_counter()
                    with TemporaryFile(suffix=".jpg") as crop_file:
                        image.crop(crop_box).save(crop_file, format="JPEG", quality=95)
                        crop_file.seek(0)
                        with Image.open(crop_file) as source:
                            crop = source.convert("RGB")
                    verify_prompt = (
                        "What is the main object in this image? Answer with exactly one word "
                        "from: can, bottle, carton, paper, other. "
                        "Use bottle for glass or any plastic bottle, carton for drink cartons, "
                        "and paper for other paper items such as paper cups or crumpled paper."
                    )
                    processor.apply_chat_template = (
                        lambda *a, **kw: template(*a, **kw, enable_thinking=False)
                    )
                    verify_inputs, _ = build_inputs(processor, crop, verify_prompt, device)
                    _, verify_answer, _ = generate_completion(model, processor, verify_inputs, 8, mask_id)
                    torch.cuda.synchronize(device)
                    result.update(verify_class=parse_verify_class(verify_answer),
                                  verify_answer=verify_answer, verify_s=time.perf_counter() - verify_start)
        return result

    return detect


def handle(detect, line):
    mask = False
    verify = False
    try:
        request = json.loads(line)
        mask = request.get("mask") is True
        verify = request.get("verify") is True
        image, command, think = request["image"], request["command"], request["think"]
        if not isinstance(image, str) or not isinstance(command, str) or not isinstance(think, bool):
            raise ValueError("expected image and command strings and a think boolean")
        options = {}
        if mask:
            options["mask"] = True
        if verify:
            options["verify"] = True
        return detect(image, command, think, **options)
    except Exception:
        traceback.print_exc(file=sys.stderr)
        result = {
            "decision": "error", "boxes": [], "center": None, "gen_s": 0.0,
            "answer": "", "think": "",
        }
        if mask:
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
