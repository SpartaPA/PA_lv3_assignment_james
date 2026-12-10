import pytest
"""CPU integration test for the real autonomous episode format."""
from io import BytesIO
import json
import os
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image

from run_recorder import RunRecorder

ROOT = Path(__file__).resolve().parents[1]


def test_record_and_convert(tmp_path):
    recorder = RunRecorder("캔을 집어", "can", closed_raw=0.4, open_sign=-1,
                           root=tmp_path / "real_auto")
    frame = np.full((480, 640, 3), [20, 80, 120], dtype=np.uint8)
    compressed = BytesIO()
    Image.fromarray(frame).save(compressed, format="JPEG")
    joints = [-2.4, -2.1, 0.2, 0.7]
    axis = [0.4, 0.5, 0.2, 0.0, 0.3]
    recorder.set_mask_axis(axis)

    assert recorder.sample(12.0, compressed.getvalue(), joints, 0.30)
    assert not recorder.sample(12.05, frame, joints, 0.28)
    assert recorder.sample(12.1, frame, joints, 0.27)
    lifted = [-2.4, -2.4, 0.2, 0.7]
    assert recorder.sample(12.2, frame, lifted, 0.29)
    recorder.stop()
    assert not recorder.sample(12.3, frame, joints, 0.29)
    folder = recorder.finish("DONE(holding)")
    assert recorder.finish("DONE(holding)") == folder

    meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    assert (meta["source"], meta["label"], meta["status"], meta["joint1_frame"]) == (
        "autonomous", None, "DONE(holding)", "reassembled_20261204",
    )
    assert meta["num_frames"] == 3
    with Image.open(folder / "rgb/000002.png") as image:
        assert image.size == (640, 480)
        np.testing.assert_array_equal(image, frame)
    with np.load(folder / "data_raw_gripper.npz") as raw, np.load(folder / "data.npz") as data:
        assert {key: data[key].shape for key in data.files} == {
            "t": (3,), "state": (3, 5), "action": (3, 5), "env_state": (3, 7),
        }
        np.testing.assert_allclose(data["t"], [0, 0.1, 0.2])
        np.testing.assert_allclose(data["state"][:, 4], [0, 0.03, 0.01], atol=1e-7)
        np.testing.assert_allclose(raw["state"][:, 4], [0.30, 0.27, 0.29])
        np.testing.assert_allclose(data["state"][-1, :4], lifted)
        np.testing.assert_allclose(data["action"][:-1], data["state"][1:])
        np.testing.assert_allclose(data["action"][-1], data["state"][-1])
        np.testing.assert_array_equal(data["env_state"][0], [1, 0, 0, 0, 0, 0, 0])

    converter = ROOT / "recycle_vla/tools/episodes_to_lerobot.py"
    if not converter.is_file() or not (ROOT / "act_test/.venv/bin/python").is_file():
        pytest.skip("LeRobot conversion check needs the pa22 laptop layout (recycle_vla, act_test)")
    labels = tmp_path / "axes.json"
    labels.write_text(json.dumps({folder.name: {"mask_axis": meta["mask_axis"]}}))
    dataset = tmp_path / "lerobot"
    result = subprocess.run([
        str(ROOT / "act_test/.venv/bin/python"),
        str(ROOT / "recycle_vla/tools/episodes_to_lerobot.py"),
        str(folder), "--root", str(dataset), "--repo-id", "local/recorder_test",
        "--gripper-relative", "--mask-axis-json", str(labels),
        "--smooth-window", "5", "--compress-still",
    ], env={**os.environ, "CUDA_VISIBLE_DEVICES": "", "HF_HOME": str(tmp_path / "hf")},
        capture_output=True, text=True, timeout=90)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "Saved 1 episodes, 3 frames" in result.stdout
    info = json.loads((dataset / "meta/info.json").read_text())
    assert info["total_episodes"] == 1
    assert info["features"]["observation.environment_state"]["shape"] == [9]
