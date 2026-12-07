#!/usr/bin/env python3
"""Review autonomous pick episodes and record human success labels."""
import argparse
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

DEFAULT_ROOT = Path(__file__).resolve().parents[1] / "recycle_vla/data/real_auto"


def read_meta(folder):
    return json.loads((folder / "meta.json").read_text(encoding="utf-8"))


def set_label(folder, label):
    meta = read_meta(folder)
    meta["label"] = label
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=folder, delete=False) as output:
        json.dump(meta, output, ensure_ascii=False, indent=2)
        output.write("\n")
    Path(output.name).replace(folder / "meta.json")


def review(folder):
    meta = read_meta(folder)
    if meta.get("label") is not None:
        return
    frames = sorted((folder / "rgb").glob("*.png"))
    print(f"\n{folder}\nStatus: {meta['status']}\nTask: {meta['task']}")
    if frames:
        print(f"First frame: {frames[0]}\nLast frame:  {frames[-1]}")
    else:
        print("No wrist frames were recorded.")
    while True:
        answer = input("Correct object picked? [y/n/s] ").strip().lower()
        if answer in ("y", "n"):
            set_label(folder, answer)
            return
        if answer == "s":
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--episode", type=Path, help="prompt for one episode")
    mode.add_argument("--set", nargs=2, metavar=("FOLDER", "LABEL"))
    args = parser.parse_args()

    def resolve(folder):
        if not folder.is_absolute() and not folder.is_dir():
            folder = args.root / folder
        return folder.resolve()

    try:
        if args.set:
            folder, label = args.set
            if label not in ("y", "n"):
                parser.error("--set requires y or n")
            set_label(resolve(Path(folder)), label)
        elif args.episode:
            review(resolve(args.episode))
        else:
            for meta in sorted(args.root.glob("*/meta.json")):
                if not meta.parent.name.startswith("."):
                    review(meta.parent.resolve())
    except EOFError:
        return 1
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"{parser.prog}: {exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
