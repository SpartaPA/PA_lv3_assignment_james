#!/usr/bin/env python3
"""팀 Dynamixel 설정 기준 맞추기 (바퀴 ID 1·2, 팔 11~14, 그리퍼 15 — X 시리즈, Protocol 2.0). 기준표: docs/dxl_standard.md

팀 기준값은 tools/dxl/standard.json. 로봇 컴퓨터(ssh)에서, 로봇 기동 끄고 배터리 12V 켜고 팔을 접은 뒤:

  tools/dxl/opencr_dump.sh setup $(hostname)   # 기준과 다른 값만 써서 맞추고 다시 읽어 robots/<호스트>.json 저장 (yes 한 번)
  tools/dxl/opencr_dump.sh $(hostname)         # 읽기만
  python3 tools/dxl/dxl_check.py check --name <호스트>   # 하드웨어 없이: 저장된 실측이 기준과 같은지 (빌드 때 자동)
  python3 tools/dxl/dxl_check.py compare                 # robots/*.json 끼리 다른 값만 표로
  tools/dxl/opencr_dump.sh zero $(hostname)    # 관절 영점: 팔을 ㄱ자로 잡고 읽은 값이 0 근처인지 (토크 OFF, 쓰기 없음)

opencr_dump.sh 는 OpenCR 를 잠깐 중계(usb_to_dxl)로 바꿨다가 끝나면(실패해도) 로봇 펌웨어 V261126F3 로 되돌린다 (U2D2 불필요).
setup: 쓸 모터만 토크 OFF (팔이 처질 수 있음) → EEPROM 쓰기 → 그리퍼 게인(RAM)은 모터 백업 + Startup Configuration
RAM 복원으로 켤 때마다 복원 → 재부팅해 확인. ID·통신 속도는 쓰지 않는다 (기준과 다르면 알리기만).
<호스트>: 로봇 컴퓨터 호스트 이름 (papimon, pa05 …) = robots/<호스트>.json 파일 이름 = compare 표의 열 이름.
"""
import argparse
import glob
import json
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOTS = os.path.join(HERE, 'robots')
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros2', 'platform', 'third_party', 'dynamixel_sdk', 'src'))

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
STARTUP_CONFIG, LED, BACKUP_READY, POS_D, POS_P = 60, 65, 147, 80, 84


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


def check_against(std, robot):
    """기준(standard.json)과 다른 항목 → [(id, 항목, 실측, 기준)]. 모터가 없으면 항목 '모터 없음'."""
    out = []
    for i in sorted(std, key=int):
        if i not in robot:
            out.append((int(i), '모터 없음', None, None))
            continue
        for name, want in std[i].items():
            if robot[i].get(name) != want:
                out.append((int(i), name, robot[i].get(name), want))
    return out


def backup_packet(dxl_id):
    """Protocol 2.0 Control Table Backup(0x20) 저장 요청: 파라미터 0x01 + 'CTRL'. RAM 값을 모터 안 백업 영역에 저장한다."""
    pkt = [0] * 15
    pkt[4], pkt[5], pkt[6], pkt[7] = dxl_id, 8, 0, 0x20
    pkt[8:13] = [0x01, 0x43, 0x54, 0x52, 0x4C]
    return pkt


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

STANDARD = os.path.join(HERE, 'standard.json')
WRITABLE = {f[2] for f in FIELDS if f[3] == 'eeprom'}    # setup 이 쓰는 EEPROM 항목 (ID·통신 속도 제외)
GAINS = ('Position P Gain', 'Position D Gain')           # RAM: 백업 + 켤 때 복원으로 맞춤


def print_diffs(diffs):
    for i, name, got, want in diffs:
        tail = '' if name == '모터 없음' else f'{show(name, got)}  →  기준 {show(name, want)}'
        print(f'  ID {i:2d} {NAMES.get(i, "?"):6s} {name:22s} {tail}')


def save(name, data):
    os.makedirs(ROBOTS, exist_ok=True)
    path = os.path.join(ROBOTS, f'{name}.json')
    json.dump(data, open(path, 'w'), indent=1, ensure_ascii=False)
    return path


def cmd_dump(a):
    ph, pk = open_bus(a.port, a.baud)
    data = read_all(ph, pk, scan(ph, pk))
    ph.closePort()
    for i, vals in data.items():
        print(f'\n[ID {i} {NAMES.get(int(i), "?")}]')
        for name, v in vals.items():
            print(f'  {name:22s} {show(name, v)}')
    print(f'\n저장: {save(a.name, data)}  → git 에 올려 팀과 공유')
    diffs = check_against(json.load(open(STANDARD)), data)
    print('팀 기준과 같음' if not diffs else f'팀 기준과 다른 항목 {len(diffs)}개 → opencr_dump.sh setup {a.name}')
    print_diffs(diffs)


def cmd_compare(a):
    robots = load_robots()
    if not robots:
        sys.exit(f'{ROBOTS}/*.json 이 없음')
    robots = {'(기준)': json.load(open(STANDARD)), **robots}
    names = list(robots)
    rows = diff_table(robots)
    print(f'기준 + 로봇 {len(names) - 1}대. 다른 항목 {len(rows)}개 (* = 기준과 다름, 정보 항목은 기준 없음)\n')
    print('| ID | 모터 | 항목 | ' + ' | '.join(names) + ' |')
    print('|' + '---|' * (3 + len(names)))
    for i, name, vals in rows:
        ref = vals['(기준)']
        cells = [show(name, vals[n]) + (' *' if n != '(기준)' and ref != '없음' and vals[n] != ref else '') for n in names]
        print(f'| {i} | {NAMES.get(i, "?")} | {name} | ' + ' | '.join(cells) + ' |')


def cmd_check(a):
    """하드웨어 없이: robots/<name>.json 이 기준과 같은지. 다르면 종료 코드 1 (빌드 경고용)."""
    name = a.name or socket.gethostname()
    path = os.path.join(ROBOTS, f'{name}.json')
    code = 0 if a.warn else 1          # --warn: 빌드용. 경고(stderr)만 내고 빌드는 계속
    if not os.path.exists(path):
        print(f'[dxl] 경고 {name}: 모터 실측 파일 없음 → 로봇에서 tools/dxl/opencr_dump.sh setup {name} 후 '
              f'tools/dxl/robots/{name}.json 커밋 (docs/dxl_standard.md)', file=sys.stderr)
        sys.exit(code)
    diffs = check_against(json.load(open(STANDARD)), json.load(open(path)))
    if diffs:
        print(f'[dxl] 경고 {name}: 팀 모터 기준과 다른 항목 {len(diffs)}개 → tools/dxl/opencr_dump.sh setup {name}',
              file=sys.stderr)
        sys.stdout = sys.stderr
        print_diffs(diffs)
        sys.exit(code)
    print(f'[dxl] {name}: 모터 설정이 팀 기준과 같음 ({path})')


def store_gains(ph, pk, i, p, d):
    """게인(RAM)을 모터 백업 영역에 저장하고 Startup Configuration bit1(RAM 복원)을 켠다 → 켤 때마다 모터가 스스로 복원.
    백업 명령의 응답은 저장 시간 때문에 시간 초과(-3001)로 오므로 Backup Ready 로 확인한다."""
    steps = [('P 쓰기', rw(pk, ph, i, POS_P, 2, p) is not None), ('D 쓰기', rw(pk, ph, i, POS_D, 2, d) is not None)]
    pk.txRxPacket(ph, backup_packet(i))
    time.sleep(1.0)
    steps.append(('백업 저장', rw(pk, ph, i, BACKUP_READY, 1) == 1))
    sc = rw(pk, ph, i, STARTUP_CONFIG, 1) or 0
    steps.append(('RAM 복원 켬', rw(pk, ph, i, STARTUP_CONFIG, 1, sc | 2) is not None))
    # 재부팅 = 전원 껐다 켬. 백업 뒤 LED 를 켜 두고 재부팅 → LED 가 꺼져 있으면 실제 재부팅, 게인은 백업에서 복원된 것
    rw(pk, ph, i, LED, 1, 1)
    pk.reboot(ph, i)
    time.sleep(2.0)
    got = (rw(pk, ph, i, POS_P, 2), rw(pk, ph, i, POS_D, 2), rw(pk, ph, i, LED, 1))
    steps.append((f'재부팅 후 P {got[0]} / D {got[1]} (LED {got[2]})', got == (p, d, 0)))
    return steps


ARM = (11, 12, 13, 14)
PRESENT_POSITION = 132
TICK_RAD = 3.141592653589793 / 2048   # recycle_hardware opencr.cpp: rad = (tick - 2048) * pi / 2048
ZERO_TOL = 0.05                       # rad (~3 deg). 넘으면 혼 조립 각도 확인


def zero_report(ticks, homing):
    """ㄱ자 자세에서 읽은 Present Position(평균 tick) → [(id, rad, 판정, Homing Offset 을 0 으로 바꿀 때 joint_states 변화 rad)]."""
    return [(i, (ticks[i] - 2048) * TICK_RAD, abs((ticks[i] - 2048) * TICK_RAD) <= ZERO_TOL, -homing[i] * TICK_RAD)
            for i in ARM]


def cmd_zero(a):
    ph, pk = open_bus(a.port, a.baud)
    homing = {i: to_signed(rw(pk, ph, i, 20, 4) or 0, 4) for i in ARM}
    for i in ARM:
        rw(pk, ph, i, TORQUE_ENABLE, 1, 0)
    print('팔 토크 OFF. 직각자를 대고 팔을 ㄱ자(모든 관절 0 — joint2 수직, joint3·4 수평 전방)로 손으로 잡은 채 Enter (q: 끝)')
    while input('> ').strip() != 'q':
        samples = [[rw(pk, ph, i, PRESENT_POSITION, 4) for i in ARM] for _ in range(20)]
        if any(v is None for s in samples for v in s):
            print('  읽기 실패 (전원·연결 확인) — 다시 Enter')
            continue
        samples = [[to_signed(v, 4) for v in s] for s in samples]
        ticks = dict(zip(ARM, [sum(c) / len(c) for c in zip(*samples)]))
        print('  관절     읽은 값(rad)   판정      Homing Offset   HO→0 이면 joint_states 변화')
        for i, rad, ok, shift in zero_report(ticks, homing):
            print(f'  {NAMES[i]:7s} {rad:+8.3f}      {"OK" if ok else "확인 필요"}   {homing[i]:+6d}        {shift:+.3f} rad')
        print(f'  기준 ±{ZERO_TOL} rad. HO 가 0 이 아니면 setup 이 0 으로 바꾼다 → 그 전에 모은 ACT 데이터는 위 변화값만큼 변환')
    ph.closePort()


def cmd_setup(a):
    std = json.load(open(STANDARD))
    ph, pk = open_bus(a.port, a.baud)
    mine = read_all(ph, pk, scan(ph, pk))
    diffs = check_against(std, mine)
    if not diffs:
        print('팀 기준과 모두 같음')
        print(f'저장: {save(a.name, mine)}')
        return ph.closePort()
    print(f'팀 기준과 다른 항목 {len(diffs)}개:')
    print_diffs(diffs)
    todo = [x for x in diffs if x[1] in WRITABLE or x[1] in GAINS]
    skip = [x for x in diffs if x not in todo]
    if skip:
        print(f'자동으로 안 바꾸는 항목 {len(skip)}개 (ID·통신 속도·모터 없음 등) → 직접 확인')
    if not todo:
        return ph.closePort()
    print('\n쓸 모터만 토크가 꺼진다 (팔이 처질 수 있음). 팔을 접은 휴식 자세에서 진행.')
    if not a.yes and input("쓰려면 'yes' 입력: ").strip() != 'yes':
        print('취소')
        return ph.closePort()
    bad = []
    for i in sorted({x[0] for x in todo}):
        if rw(pk, ph, i, TORQUE_ENABLE, 1, 0) is None:
            bad.append((i, 'Torque OFF'))
            continue
        for j, name, _, want in todo:
            if j != i or name not in WRITABLE:
                continue
            addr, size, _, _, signed, _ = BY_NAME[name]
            ok = rw(pk, ph, i, addr, size, want) is not None
            got = rw(pk, ph, i, addr, size)
            if not ok or got is None or (to_signed(got, size) if signed else got) != want:
                bad.append((i, name))
        if any(j == i and name in GAINS for j, name, _, _ in todo):
            for step, ok in store_gains(ph, pk, i, std[str(i)][GAINS[0]], std[str(i)][GAINS[1]]):
                print(f"  ID {i} {'OK ' if ok else '실패'} {step}")
                if not ok:
                    bad.append((i, step))
    after = read_all(ph, pk, scan(ph, pk))
    ph.closePort()
    left = check_against(std, after)
    print(f'\n저장: {save(a.name, after)}  → git 에 올려 팀과 공유')
    print('완료: 팀 기준과 같음' if not left else f'남은 차이 {len(left)}개 (쓰기 실패 {bad})')
    print_diffs(left)
    print('토크는 꺼진 상태. 로봇 기동(robot.launch.py)이 다시 켠다.')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest='cmd', required=True)
    for name in ('dump', 'compare', 'check', 'setup', 'zero'):
        q = s.add_parser(name)
        q.add_argument('--port')
        q.add_argument('--baud', type=int, default=1000000)
        if name in ('dump', 'setup', 'zero'):
            q.add_argument('--name', required=True, help='로봇 호스트 이름 (robots/<이름>.json)')
        if name == 'check':
            q.add_argument('--name', help='기본: 이 컴퓨터 호스트 이름')
            q.add_argument('--warn', action='store_true', help='달라도 종료 코드 0 (빌드 경고용)')
        if name == 'setup':
            q.add_argument('--yes', action='store_true', help='확인 없이 쓰기')
    a = p.parse_args(argv)
    {'dump': cmd_dump, 'compare': cmd_compare, 'check': cmd_check, 'setup': cmd_setup, 'zero': cmd_zero}[a.cmd](a)


if __name__ == '__main__':
    main()
