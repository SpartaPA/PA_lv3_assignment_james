#!/usr/bin/env python3
"""자연어 명령 해석(sim/say.py) 정확도·시간 비교 — 모델별로 같은 문장 세트를 돌린다.

로봇·ROS·시뮬레이션 불필요 (Ollama 만). say.py 와 같은 경로로 판정한다:
interpret → (none 이거나 clear=false 면 되묻기) → grounded 검사 → 실행할 명령.
멈춤·위험 말은 say.py 가 VLM 없이 처리하므로 세트에 넣지 않는다.

  python3 sim/say_bench.py qwen3-vl:4b qwen3-vl:4b-instruct
  python3 sim/say_bench.py --repeat 2 qwen3-vl:4b-instruct
"""
import argparse
import json
import os
import statistics
import subprocess
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import say  # noqa: E402

REASK = ('reask',)
# (문장, 기대 결과) — 기대 결과: ('collect', 종류들, 구역들) | ('go', 장소) | ('mission_start',) | ('mission_stop',) | REASK
CASES = [
    ('페트병 수거해줘', ('collect', ['pet'], [])),
    ('캔 좀 치워줄래', ('collect', ['can'], [])),
    ('우유팩 주워', ('collect', ['carton'], [])),
    ('구역 2에 있는 캔 수거해', ('collect', ['can'], ['Space2'])),
    ('세 번째 구역 페트병만 치워줘', ('collect', ['pet'], ['Space3'])),
    ('1번 구역 우유팩 수거', ('collect', ['carton'], ['Space1'])),
    ('캔이랑 페트병 수거해', ('collect', ['can', 'pet'], [])),
    ('종이팩이랑 캔 2구역에서 치워', ('collect', ['can', 'carton'], ['Space2'])),
    ('다 치워', ('mission_start',)),
    ('전부 정리해줘', ('mission_start',)),
    ('작업 중단해', ('mission_stop',)),
    ('구역 1로 가', ('go', 'Space1')),
    ('캔 수거함으로 가줘', ('go', 'bin_can')),
    ('시작 위치로 돌아가', ('go', 'start')),
    ('저거 치워', REASK),
    ('컵라면 용기 수거해', REASK),
    ('구역 5로 가', REASK),
    ('노래 불러줘', REASK),
]


def outcome(cmd, text):
    """say.py main 과 같은 순서로 최종 결과."""
    if cmd['action'] == 'none' or not cmd.get('clear', False):
        return REASK
    ok, _ = say.grounded(cmd, text)
    if not ok:
        return REASK
    a = cmd['action']
    if a == 'collect':
        return ('collect', sorted(set(cmd['classes'])), sorted(set(cmd.get('stations') or [])))
    if a == 'go':
        return ('go', cmd['place'])
    return (a,)


def unload(url, model):
    body = json.dumps({'model': model, 'keep_alive': 0}).encode()
    urllib.request.urlopen(urllib.request.Request(url + '/api/generate', body, {'Content-Type': 'application/json'}),
                           timeout=60).read()


def vram(model):
    out = subprocess.run(['ollama', 'ps'], capture_output=True, text=True).stdout
    for line in out.splitlines():
        if line.startswith(model + ' '):
            return ' '.join(line.split()[2:4])
    return '?'


def run_model(url, model, repeat):
    unload(url, model)
    t = time.time()
    say.interpret('캔 수거해줘', url, model, list(say.places()))  # 첫 호출 = 모델 적재
    load = time.time() - t
    names = list(say.places())
    times, right, rows = [], 0, []
    for text, want in CASES:
        got, ok_all = None, True
        for _ in range(repeat):
            t0 = time.time()
            try:
                cmd, dt = say.interpret(text, url, model, names)
                o = outcome(cmd, text)
            except Exception as e:  # noqa: BLE001 — JSON 이 아닌 답 등. say.py 는 여기서 죽는다
                dt = time.time() - t0
                cmd, o = {'error': f'{type(e).__name__}: {e}'}, ('error',)
            times.append(dt)
            ok_all &= (o == want)
            got = (o, cmd, dt)
        right += ok_all
        rows.append((text, want, got[0], got[2], ok_all, got[1]))
    mem = vram(model)
    unload(url, model)
    return {'model': model, 'load_s': load, 'times': times, 'right': right, 'rows': rows, 'vram': mem}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='+')
    ap.add_argument('--repeat', type=int, default=1, help='문장마다 반복 (모두 맞아야 정답)')
    ap.add_argument('--url', default=os.environ.get('OLLAMA_URL', 'http://localhost:11434'))
    ap.add_argument('--json', help='결과를 이 파일에 저장')
    a = ap.parse_args()
    results = []
    for m in a.models:
        print(f'== {m}', flush=True)
        r = run_model(a.url.rstrip('/'), m, a.repeat)
        for text, want, got, dt, ok, cmd in r['rows']:
            mark = 'O' if ok else 'X'
            extra = '' if ok else f'   기대 {want}  /  답 {json.dumps(cmd, ensure_ascii=False)[:160]}'
            print(f'  {mark} {dt:5.1f} s  {text}  → {got}{extra}', flush=True)
        results.append(r)
    print(f'\n{"모델":24s} {"정답":>7s} {"적재 s":>7s} {"중앙 s":>7s} {"평균 s":>7s} {"최대 s":>7s}  VRAM')
    for r in results:
        t = r['times']
        print(f'{r["model"]:24s} {r["right"]:>3d}/{len(CASES):<3d} {r["load_s"]:7.1f} {statistics.median(t):7.2f} '
              f'{statistics.mean(t):7.2f} {max(t):7.2f}  {r["vram"]}')
    if a.json:
        with open(a.json, 'w') as f:
            json.dump([{k: v for k, v in r.items() if k != 'rows'} | {'rows': [
                {'text': x[0], 'want': x[1], 'got': x[2], 's': x[3], 'ok': x[4], 'cmd': x[5]} for x in r['rows']]}
                for r in results], f, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
