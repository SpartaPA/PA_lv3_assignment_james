#!/usr/bin/env python3
"""papimon 시험 잔존 프로세스 정리 (stop·up 에서 호출). 미션·Nav2 launch 가 살아 있으면 아무것도 안 끈다.
끄는 것: 아래 목록 (내 계정의 recycle 노드·집기·감시) 만. 그 밖의 프로세스는 건드리지 않는다."""
import os
import signal
import sys
import time
from pathlib import Path

WORKERS = (
    'lv3_ws/install/recycle_navigation/lib/recycle_navigation/',
    'tools/act_pick_pa22/pick_handover.py',
    'tools/act_pick_pa22/pickd.py',
    'tools/act_pick/act_pick_server.py',
    'tools/real/mission_watch.py',
)
LAUNCHES = (('launch', 'recycle_mission'), ('launch', 'recycle_navigation'))


def procs():
    for p in Path('/proc').iterdir():
        if not p.name.isdecimal() or int(p.name) == os.getpid():
            continue
        try:
            if p.stat().st_uid != os.getuid():
                continue
            args = (p / 'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
            yield int(p.name), args
        except (OSError, UnicodeError):
            continue


def started(pid):
    try:
        return int(Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19])
    except (OSError, IndexError, ValueError):
        return 0


def main():
    live = [pid for pid, a in procs() if a[2:3] == ['launch'] and a[3:4] and a[3] in ('recycle_mission', 'recycle_navigation')]
    # launch 가 살아 있으면 그보다 먼저 뜬 것 (지난 스택의 잔존) 만 끈다. 없으면 목록 전부
    limit = min(started(pid) for pid in live) if live else float('inf')
    if live:
        print(f'launch 가 살아 있음 {live}: 그보다 먼저 뜬 잔존만 정리')
    stale = [(pid, a) for pid, a in procs() if any(w in ' '.join(a[:3]) for w in WORKERS) and started(pid) < limit]
    for pid, a in stale:
        print(f'잔존 프로세스 종료 {pid}: {" ".join(a)[:110]}')
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    for _ in range(16):
        left = [pid for pid, _ in stale if Path(f'/proc/{pid}').exists()]
        if not left:
            break
        time.sleep(0.25)
    for pid in [pid for pid, _ in stale if Path(f'/proc/{pid}').exists()]:
        print(f'SIGKILL {pid}')
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    print(f'잔존 정리: {len(stale)} 개')
    return 0


if __name__ == '__main__':
    sys.exit(main())
