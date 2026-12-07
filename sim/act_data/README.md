# ACT 학습 데이터 (시뮬 자동 시연) — 2026-12-04

Isaac 장면 `act_data` 에서 물체·자세·바닥·조명을 매번 바꾸며 계획 기반 시연(최소 저크 궤적)으로 집고,
성공한 것만 `tools/act_pick/data_tools` 에피소드 형식으로 저장한다 → `episodes_to_lerobot.py` 로 변환해 학습.

```bash
# 1) 시뮬 (실물 데이터 수집과 같은 Gate 설정: 접힌 시작 자세에서 나오므로 충돌 근사 검사 끔)
SIM_SAFETY_PARAMS=$PWD/tools/act_pick/cfg/safety_gate_nocollision.yaml \
  sim/run.sh --no-mission --no-build --no-vlm --scenario act_data
# 2) 수집 (다른 터미널, ROS 환경)
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 sim/act_data/collect.py --episodes 20 --classes can --postures standing
```

장면 (`sim/recycle_scene.py` 의 `ActData`, 시나리오 `world: act_data`)
- 실물과 같은 제품 에셋 풀(콜라캔·찌그러진 coke 6종·포켓몬 병·초코/말차 종이팩), 안 쓰는 것은 멀리 치움
- `/sim/act_data/reset` (JSON) 으로 배치·바닥 질감(`sim/assets/floor`, 실물 카펫 포함 11종)·조명을 바꾸고 `/sim/act_data/ready` 로 응답
- 컬러 카메라 fx = 실물 D435 (606.4), 손목·그리퍼 어둡게, URDF 끝점 표시 상자 숨김
- 차체 고정(팔 반동에 밀려 물체 좌표가 틀어졌음), 팔 관절 강성 200 (20 이면 끝이 약 2 cm 처짐)
- `/sim/ground_truth/object_poses` 에 자세(쿼터니언)도 발행

시연 (`tools/act_pick/demo_core.py`, 실물 `auto_demo.py` 와 같은 계획)
- 세운 물체: 반지름 방향으로 30° 기울여 접근, 끝점을 축보다 2 cm 깊이(`--tip-advance`, URDF 끝점 = 손가락 끝)
- 누운 물체: 닿는 가장 가파른 각(85~45°). 손목 회전이 없어 긴 축이 반지름 방향 ±35° 일 때만 배치
- 배치 거리 joint1 축에서 0.24~0.30 m (더 멀면 들어 올릴 힘 부족), 시작 자세에서 화면 가운데 근처
- 25% 는 틀린 접근점에 갔다가 고치는 회복 시연, 30% 는 다른 물체 하나를 같이 둠
- 성공 = 들어 올린 뒤 물체 실제 높이 +3 cm. 관절값은 URDF(=papimon) 기준

결과 (2026-12-04): 세운 캔 8/10 (10회).
