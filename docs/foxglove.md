# Foxglove 로 실물 주행 보기

로봇(Pi) 에서 `foxglove_bridge` 를 띄우고 노트북 Foxglove 앱이 웹소켓으로 붙는다. 노트북에 ROS 는 필요 없다.

```
Pi: robot.launch foxglove:=true ── ws :8765 ── Wi-Fi ──▶ Mac/PC Foxglove 앱 (docs/foxglove_layout.json)
```

## 1. 설치 (Pi, 한 번)

```bash
sudo apt install ros-lyrical-foxglove-bridge
```

## 2. 실행

```bash
ros2 launch recycle_bringup robot.launch.py foxglove:=true                       # 영상 5 Hz
ros2 launch recycle_bringup robot.launch.py foxglove:=true foxglove_image_hz:=0  # 영상 빼고 (Wi-Fi 가 약할 때)
```

- 읽기 전용: 발행·서비스·파라미터 변경 기능을 껐다. Foxglove 에서 `/cmd_vel` 등을 보내 Safety Gate 를 건드릴 수 없다.
- 보내는 토픽은 `robot.launch.py` 의 `FOXGLOVE_TOPICS`. 원본 영상·깊이는 빼고 `/foxglove/camera/compressed` (솎은 손목 영상) 만 보낸다.
- Nav2·mission 을 PC 에서 돌리면 `/map`·`/plan`·`/mission/*` 은 Pi 의 DDS 탐색 범위 안에 있을 때만 보인다.

## 3. 연결 (Mac/PC)

1. Foxglove 앱 → Open connection → Foxglove WebSocket → `ws://<Pi 호스트명>.local:8765`
2. Layouts → Import from file → `docs/foxglove_layout.json`

레이아웃: 3D (지도·스캔·경로·로봇 모델) / 손목 영상 / 주행 속도 (명령 → Gate 출력 → odom) / 관절 위치 / `/safety/status`·`/mission/status` / 로그 (warn 이상).
관절 그래프는 `/joint_states` 배열 순서로 그린다. 순서는 `ros2 topic echo /joint_states --once` 의 `name` 으로 확인해 라벨을 고친다.
로봇 모델이 안 보이면 3D 패널 → Custom layers → URDF (topic `/robot_description`) 를 추가한다.

## 4. 부하 (추정, Pi 실측 전)

| 상황 | Wi-Fi | Pi CPU |
|---|---|---|
| 접속 없음 (또는 영상 패널 닫음) | 0 (브리지는 구독된 토픽만 받는다) | 거의 0: 영상 솎기 노드가 카메라 구독을 끊어 JPEG 압축도 안 함 (VLM·VLA 가 받고 있으면 그쪽 몫) |
| 이 레이아웃으로 접속 | 약 0.3~0.5 MB/s (2.5~4 Mbps): 영상 5 Hz 150~300 KB/s + tf·joint_states·odom 50 Hz 약 100 KB/s + 스캔 | 브리지 약 5~10 % + 영상 솎기 1~3 % (+ VLM·VLA 가 꺼져 있으면 15 fps JPEG 압축 약 5~10 %) |

- 제어 루프 (controller_manager 50 Hz, Safety Gate) 는 별도 프로세스라 직접 느려지지 않는다. 위험은 Wi-Fi 경쟁: VLM·VLA 가 받는 원본 압축 영상 (15 fps) 과 같은 대역을 쓴다.
- `send_buffer_limit` 2 MB: Wi-Fi 가 밀리면 쌓지 않고 버린다 (화면이 끊길 뿐 몇 초씩 늦게 보이지 않는다).
- 원본 영상·깊이·global costmap 을 패널에서 열면 부하가 크게 는다 (그래서 목록에서 뺐다).

실측 (Pi, 접속 전후 비교):

```bash
top -p "$(pgrep -d, -f 'foxglove_bridge|image_throttle')"   # CPU·메모리
ros2 topic hz /joint_states                                   # 50 Hz 유지되는지
cat /proc/net/dev | grep wlan0                                # 10 초 간격 두 번 → 송신 바이트 차이 / 10
```

## 5. 기록 다시 보기

`record.launch.py` 로 남긴 bag 은 MCAP 이라 Foxglove 에서 그대로 열린다 (Open local file). 영상 토픽 이름은
`/camera/color/image_throttled/compressed` 이므로 Image 패널 토픽만 바꾼다.
