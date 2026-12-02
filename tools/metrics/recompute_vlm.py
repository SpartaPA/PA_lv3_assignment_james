#!/usr/bin/env python3
"""[작성 예정 — VLM 선택 브랜치 머지 뒤] VLM 선택·보류 재계산.

할 일: vlm_log.jsonl / bag /recycle/vlm_log 의 원출력(raw_output) 을 mission·vlm_verifier 와 **같은** 판단 규칙 함수
(select | ambiguous | absent 를 정하는 함수, VLM 선택 브랜치에서 생김) 에 다시 넣어 기록된 verdict·hold_reason 과 대조한다.
모델을 다시 돌리지 않는다. 판단 규칙 함수가 develop 에 들어오기 전에는 같은 함수를 쓸 수 없어 구현하지 않는다
(여기서 규칙을 따로 베끼면 "같은 코드로 재계산" 이 아니게 된다).

  python3 tools/metrics/recompute_vlm.py <vlm_log.jsonl>     # 지금은 안내만 하고 종료 코드 2
"""
import sys

if __name__ == '__main__':
    print('recompute_vlm: 작성 예정 (VLM 선택 브랜치 머지 뒤). 지금은 metrics.py 가 verdict 개수만 센다.', file=sys.stderr)
    sys.exit(2)
