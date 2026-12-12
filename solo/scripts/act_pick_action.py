#!/usr/bin/env python3
"""팀 ACT 집기 서버(/act_pick, tools/act_pick/act_pick_server.py: Lens-0 + ACT)에 한 번 집기를 맡긴다 (12-11).

mission_node 의 act_pick_script 로 쓴다 (pick_method:=act). solo act_pick.sh (act_runner 직접 실행) 대신,
이미 떠 있는 팀 서버에 액션으로 보낸다 → 로봇별 설정(관절 영점·그리퍼·URDF)은 서버 설정(ACT_CFG) 하나만 맞추면 된다.
  scripts/act_pick_action.py can|pet|carton
종료 코드: 0 = 집음, 1 = 못 집음, 2 = 서버 없음·거부.
SOLO_RUN_DIR 가 있으면 그 폴더 mission.jsonl 에 act_pick 줄(요청·단계별 시간·결과)을 덧붙인다 (회차 기록 · VLA 실행 근거)
"""
import json
import re
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from recycle_interfaces.action import ActPick

KOREAN = {"can": "캔", "pet": "페트병", "carton": "종이팩"}


def record(line):
    d = os.environ.get("SOLO_RUN_DIR")
    if not d:
        return
    line.update(type="act_pick", run_id=os.path.basename(d), t=time.time())
    with open(os.path.join(d, "mission.jsonl"), "a", encoding="utf-8") as f:
        f.write(json.dumps(line, ensure_ascii=False) + "\n")


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in KOREAN:
        print("사용: act_pick_action.py can|pet|carton", file=sys.stderr)
        return 2
    cls = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node("solo_act_pick")
    client = ActionClient(node, ActPick, "/act_pick")
    command = f"{KOREAN[cls]}을 집어"
    t0 = time.time()
    if not client.wait_for_server(timeout_sec=10.0):
        print("/act_pick 서버 없음 — 노트북에서 act_pick_server 가 떠 있나?", file=sys.stderr)
        record({"class": cls, "command": command, "result": "no_server"})
        return 2
    stages, last = [], {"stage": "", "t": t0}

    def on_feedback(fb):
        st = fb.feedback.stage
        if st != last["stage"]:
            now = time.time()
            if last["stage"]:
                stages.append([last["stage"], round(now - last["t"], 2)])
            print(f"  ACT 단계: {st}", flush=True)
            last.update(stage=st, t=now)

    fut = client.send_goal_async(ActPick.Goal(class_name=cls, command=command), feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, fut)
    gh = fut.result()
    if not gh.accepted:
        print("/act_pick 가 goal 을 거부", file=sys.stderr)
        record({"class": cls, "command": command, "result": "rejected"})
        return 2
    res_fut = gh.get_result_async()
    rclpy.spin_until_future_complete(node, res_fut)
    r = res_fut.result().result
    if last["stage"]:
        stages.append([last["stage"], round(time.time() - last["t"], 2)])
    print(f"ACT 결과: {'집음' if r.success else '못 집음'} — {r.message} (그리퍼 {r.gripper_position:.4f})", flush=True)
    record({"class": cls, "command": command, "result": "success" if r.success else "fail", "holding": bool(r.holding),
            "message": r.message, "gripper": r.gripper_position, "stages": stages, "seconds": round(time.time() - t0, 2)})
    # 서버가 가까이서 다른 종류로 보고 거절했으면 그 종류를 mission 에 알린다 (data/last_pick.yaml material, 12-12)
    # 못 집은 까닭도 남긴다 (reason: far = 닿는 자세 없음·멂 → 다가감, near = 너무 가까움·차체 충돌 → 물러남)
    if not r.success:
        msg = r.message or ""
        m = re.search(r"종류 다름: .* 가까이 보니 (can|pet|carton)", msg)
        # absent = Lens 상자에 깊이가 없음 (손가락·기둥을 잡음), lens_none = Lens 가 그 종류를 못 찾음 (12-12)
        reason = ("far" if "멂" in msg else "near" if ("too close" in msg or "base_link" in msg)
                  else "absent" if "깊이 없음" in msg else "lens_none" if "Lens-0: none" in msg else "other")
        data = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data")
        with open(os.path.join(data, "last_pick.yaml"), "w", encoding="utf-8") as f:
            if m:
                f.write(f"material: {m.group(1)}\n")
            f.write(f"reason: {reason}\n")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if r.success else 1


if __name__ == "__main__":
    sys.exit(main())
