#!/usr/bin/env python3
"""팀원 로봇 Dynamixel 설정 맞추기 (바퀴 ID 1·2, 팔 11~14, 그리퍼 15 — X 시리즈, Protocol 2.0).

연결: U2D2 가 없으면 tools/dxl/opencr_dump.sh <로봇이름> 하나로 (OpenCR 를 잠깐 중계로 바꿔 읽고 로봇 펌웨어로 되돌림,
      로봇 컴퓨터에 ssh 로 들어가 실행하면 됨 — 노트북 연결 불필요). ROS 기동은 꺼 둔다.
<로봇이름>: 각 로봇 컴퓨터 호스트 이름 (papimon, pa05 …). robots/<로봇이름>.json 파일 이름이자 compare 표의 열 이름.

  python3 tools/dxl/dxl_check.py dump --name <이름>   # 1) 각자: 내 로봇 값 읽기 → tools/dxl/robots/<이름>.json (커밋해서 공유)
  python3 tools/dxl/dxl_check.py compare              # 2) 누구나: robots/*.json 중 서로 다른 값만 표로
  python3 tools/dxl/dxl_check.py apply                # 3) 각자: 기준(robots/papimon.json)과 다른 EEPROM 값을 한 번에 써서 맞춤

apply 는 다른 항목을 보여 주고 'yes' 를 한 번 받은 뒤: 그 모터 토크 OFF → 쓰기 → 다시 읽어 확인.
토크가 꺼지면 팔이 처진다 → 팔을 접은 휴식 자세(바닥·받침에 닿은 상태)에서 실행.
ID·통신 속도·프로토콜은 쓰지 않는다. Homing Offset(관절 영점)은 로봇별 보정일 수 있어 --with-homing 일 때만 쓴다.
RAM 값(게인)은 비교만 한다 (전원을 끄면 기본값으로 돌아감).
옵션: --port /dev/ttyUSB0 (기본: 자동), --baud 1000000, --ref <json>
"""
import argparse
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOTS = os.path.join(HERE, 'robots')
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros2', 'dynamixel_sdk', 'src'))

NAMES = {1: '바퀴 왼쪽', 2: '바퀴 오른쪽', 11: 'joint1', 12: 'joint2', 13: 'joint3', 14: 'joint4', 15: '그리퍼'}
BAUD = {0: '9600', 1: '57600', 2: '115200', 3: '1M', 4: '2M', 5: '3M', 6: '4M', 7: '4.5M'}
MODE = {0: '전류', 1: '속도', 3: '위치', 4: '확장위치', 5: '전류기반위치', 16: 'PWM'}

# (주소, 크기, 이름, 영역, 부호, 사람이 읽는 값)  영역: info(비교만) / eeprom(apply 대상) / ram(비교만)
FIELDS = [
    (0, 2, 'Model Number', 'info', False, None),
    (6, 1, 'Firmware Version', 'info', False, None),
    (8, 1, 'Baud Rate', 'info', False, lambda v: BAUD.get(v, v)),
    (12, 1, 'Secondary ID', 'info', False, None),
    (13, 1, 'Protocol Type', 'info', False, None),
    (9, 1, 'Return Delay Time', 'eeprom', False, lambda v: f'{v * 2} us'),
    (10, 1, 'Drive Mode', 'eeprom', False,
     lambda v: f"0x{v:02x} ({'역방향' if v & 1 else '정방향'}, {'시간' if v & 4 else '속도'}기준 프로파일)"),
    (11, 1, 'Operating Mode', 'eeprom', False, lambda v: MODE.get(v, v)),
    (20, 4, 'Homing Offset', 'eeprom', True, lambda v: f'{v * 0.088:.1f} deg'),
    (24, 4, 'Moving Threshold', 'eeprom', False, lambda v: f'{v * 0.229:.1f} rpm'),
    (31, 1, 'Temperature Limit', 'eeprom', False, lambda v: f'{v} C'),
    (32, 2, 'Max Voltage Limit', 'eeprom', False, lambda v: f'{v / 10:.1f} V'),
    (34, 2, 'Min Voltage Limit', 'eeprom', False, lambda v: f'{v / 10:.1f} V'),
    (36, 2, 'PWM Limit', 'eeprom', False, lambda v: f'{v / 885 * 100:.0f} %'),
    (38, 2, 'Current Limit', 'eeprom', False, lambda v: f'{v * 2.69:.0f} mA'),
    (44, 4, 'Velocity Limit', 'eeprom', False, lambda v: f'{v * 0.229 * 0.10472:.2f} rad/s'),
    (48, 4, 'Max Position Limit', 'eeprom', False, lambda v: f'{(v - 2048) * 0.088:.1f} deg'),
    (52, 4, 'Min Position Limit', 'eeprom', False, lambda v: f'{(v - 2048) * 0.088:.1f} deg'),
    (60, 1, 'Startup Configuration', 'eeprom', False,  # 펌웨어 v46+: bit0 켜질 때 토크 ON, bit1 RAM 백업값 복원
     lambda v: f"0x{v:02x} (토크ON {'예' if v & 1 else '아니오'}, RAM복원 {'예' if v & 2 else '아니오'})"),
    (62, 1, 'PWM Slope', 'eeprom', False, None),
    (63, 1, 'Shutdown', 'eeprom', False, lambda v: f'0x{v:02x}'),
    (68, 1, 'Status Return Level', 'ram', False, None),
    (76, 2, 'Velocity I Gain', 'ram', False, None),
    (78, 2, 'Velocity P Gain', 'ram', False, None),
    (80, 2, 'Position D Gain', 'ram', False, None),
    (82, 2, 'Position I Gain', 'ram', False, None),
    (84, 2, 'Position P Gain', 'ram', False, None),
    (88, 2, 'Feedforward 2nd Gain', 'ram', False, None),
    (90, 2, 'Feedforward 1st Gain', 'ram', False, None),
]
BY_NAME = {f[2]: f for f in FIELDS}
TORQUE_ENABLE = 64


def show(name, v):
    f = BY_NAME[name]
    return str(v) if v is None or f[5] is None else f'{v} ({f[5](v)})'


def to_signed(v, size):
    bits = 8 * size
    return v - (1 << bits) if v >= 1 << (bits - 1) else v


# ---------- 비교·계획 (하드웨어 없이 시험 가능) ----------

def diff_table(robots, ref=None):
    """robots: {로봇: {id(str): {항목: 값}}} → 서로 다른 (id, 항목) 행 [(id, 항목, {로봇: 값})]."""
    ids = sorted({int(i) for r in robots.values() for i in r})
    rows = []
    for i in ids:
        for f in FIELDS:
            vals = {name: r.get(str(i), {}).get(f[2], '없음') for name, r in robots.items()}
            if len(set(map(str, vals.values()))) > 1:
                rows.append((i, f[2], vals))
    return rows


def plan_writes(ref, mine, with_homing=False):
    """기준과 다른 EEPROM 항목 → [(id, 항목, 내 값, 기준 값)]. 기준·내 로봇 중 한쪽에만 있는 모터는 건너뜀."""
    out = []
    for i in sorted(set(ref) & set(mine), key=int):
        for addr, size, name, area, _, _ in FIELDS:
            if area != 'eeprom' or (name == 'Homing Offset' and not with_homing):
                continue
            a, b = mine[i].get(name), ref[i].get(name)
            if a is not None and b is not None and a != b:
                out.append((int(i), name, a, b))
    return out


# ---------- 하드웨어 ----------

def open_bus(port, baud):
    try:
        from dynamixel_sdk import PortHandler, PacketHandler
    except ImportError as e:
        sys.exit(f'dynamixel_sdk 를 불러오지 못함 ({e}). pyserial 필요: sudo apt install python3-serial')
    if not port:
        cands = sorted(glob.glob('/dev/serial/by-id/*FTDI*') + glob.glob('/dev/serial/by-id/*OpenCR*')
                       + glob.glob('/dev/cu.usbserial-*') + glob.glob('/dev/cu.usbmodem*'))
        if len(cands) != 1:
            sys.exit(f'포트를 하나로 못 정함 → --port 로 지정. 후보: {cands or "없음 (ls /dev/ttyUSB* /dev/ttyACM*)"}')
        port = cands[0]
    ph, pk = PortHandler(port), PacketHandler(2.0)
    if not ph.openPort() or not ph.setBaudRate(baud):
        sys.exit(f'{port} 를 {baud} 로 열지 못함 (ROS 기동·Wizard 가 쓰고 있지 않은지 확인)')
    print(f'포트 {port} @ {baud}')
    return ph, pk


def scan(ph, pk):
    found, res = pk.broadcastPing(ph)
    ids = sorted(found) if res == 0 and found else [i for i in NAMES if pk.ping(ph, i)[1] == 0]
    if not ids:
        sys.exit('모터가 안 보임: 전원(OpenCR 12V)·연결·통신 속도(--baud 57600 공장값?) 확인')
    return ids


def rw(pk, ph, dxl_id, addr, size, value=None):
    for _ in range(3):
        if value is None:
            fn = {1: pk.read1ByteTxRx, 2: pk.read2ByteTxRx, 4: pk.read4ByteTxRx}[size]
            v, res, err = fn(ph, dxl_id, addr)
        else:
            fn = {1: pk.write1ByteTxRx, 2: pk.write2ByteTxRx, 4: pk.write4ByteTxRx}[size]
            res, err = fn(ph, dxl_id, addr, value & ((1 << (8 * size)) - 1))
            v = value
        if res == 0:
            return v
    return None


def read_all(ph, pk, ids):
    out = {}
    for i in ids:
        vals = {}
        for addr, size, name, _, signed, _ in FIELDS:
            v = rw(pk, ph, i, addr, size)
            vals[name] = to_signed(v, size) if (v is not None and signed) else v
        out[str(i)] = vals
    return out


def load_robots():
    return {os.path.basename(p)[:-5]: json.load(open(p)) for p in sorted(glob.glob(os.path.join(ROBOTS, '*.json')))}


# ---------- 명령 ----------

def cmd_dump(a):
    ph, pk = open_bus(a.port, a.baud)
    data = read_all(ph, pk, scan(ph, pk))
    ph.closePort()
    for i, vals in data.items():
        print(f'\n[ID {i} {NAMES.get(int(i), "?")}]')
        for name, v in vals.items():
            print(f'  {name:22s} {show(name, v)}')
    os.makedirs(ROBOTS, exist_ok=True)
    path = os.path.join(ROBOTS, f'{a.name}.json')
    json.dump(data, open(path, 'w'), indent=1, ensure_ascii=False)
    print(f'\n저장: {path}  → git 에 올려 팀과 공유')


def cmd_compare(a):
    robots = load_robots()
    if len(robots) < 2:
        sys.exit(f'비교할 파일이 {len(robots)}개: 각자 dump 한 {ROBOTS}/*.json 이 2개 이상 필요')
    ref = os.path.basename(a.ref)[:-5] if a.ref else ('papimon' if 'papimon' in robots else next(iter(robots)))
    names = [ref] + [n for n in robots if n != ref]
    rows = diff_table({n: robots[n] for n in names})
    print(f'로봇 {len(names)}대, 기준 {ref}. 다른 항목 {len(rows)}개 (* = 기준과 다름)\n')
    print('| ID | 모터 | 항목 | 영역 | ' + ' | '.join(names) + ' |')
    print('|' + '---|' * (4 + len(names)))
    for i, name, vals in rows:
        cells = [show(name, vals[n]) + (' *' if n != ref and vals[n] != vals[ref] else '') for n in names]
        print(f'| {i} | {NAMES.get(i, "?")} | {name} | {BY_NAME[name][3]} | ' + ' | '.join(cells) + ' |')
    if not rows:
        print('모두 같음')


def cmd_apply(a):
    ref_path = a.ref or os.path.join(ROBOTS, 'papimon.json')
    ref = json.load(open(ref_path))
    ph, pk = open_bus(a.port, a.baud)
    ids = scan(ph, pk)
    mine = read_all(ph, pk, ids)
    plan = plan_writes(ref, mine, a.with_homing)
    missing = sorted(set(ref) - set(mine), key=int)
    if missing:
        print(f'기준에는 있고 이 로봇엔 안 보이는 모터: {missing} (건너뜀)')
    if not plan:
        print(f'기준({os.path.basename(ref_path)})과 EEPROM 값이 모두 같음')
        return ph.closePort()
    print(f'기준 {os.path.basename(ref_path)} 과 다른 EEPROM 항목:')
    for i, name, mv, rv in plan:
        print(f'  ID {i:2d} {NAMES.get(i, "?"):6s} {name:20s} {show(name, mv)}  →  {show(name, rv)}')
    print('\n해당 모터는 토크가 꺼진다 (팔이 처짐). 팔을 접은 휴식 자세에서 진행.')
    if a.yes is False and input("쓰려면 'yes' 입력: ").strip() != 'yes':
        print('취소')
        return ph.closePort()
    bad = []
    for i in sorted({p[0] for p in plan}):
        if rw(pk, ph, i, TORQUE_ENABLE, 1, 0) is None:
            bad.append((i, 'Torque OFF'))
            continue
        for j, name, _, rv in plan:
            if j != i:
                continue
            addr, size, _, _, signed, _ = BY_NAME[name]
            got = rw(pk, ph, i, addr, size, rv) is not None and rw(pk, ph, i, addr, size)
            if got is None or got is False or (to_signed(got, size) if signed else got) != rv:
                bad.append((i, name))
    ph.closePort()
    print('완료: 모두 기준과 같음' if not bad else f'실패: {bad} (연결 확인 후 다시 실행)')
    print('토크는 꺼진 상태로 둔다. 로봇 기동(robot.launch.py)이 다시 켠다.')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest='cmd', required=True)
    for name in ('dump', 'compare', 'apply'):
        q = s.add_parser(name)
        q.add_argument('--port')
        q.add_argument('--baud', type=int, default=1000000)
        q.add_argument('--ref', help='기준 json (compare·apply, 기본 robots/papimon.json)')
        if name == 'dump':
            q.add_argument('--name', required=True, help='로봇 이름 (파일 이름)')
        if name == 'apply':
            q.add_argument('--with-homing', action='store_true', help='Homing Offset(관절 영점)도 기준값으로')
            q.add_argument('--yes', action='store_true', help='확인 없이 쓰기')
    a = p.parse_args(argv)
    {'dump': cmd_dump, 'compare': cmd_compare, 'apply': cmd_apply}[a.cmd](a)


if __name__ == '__main__':
    main()
