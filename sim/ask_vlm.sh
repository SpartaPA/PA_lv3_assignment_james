#!/usr/bin/env bash
# 로봇 카메라에 지금 보이는 장면을 VLM(Ollama)에게 묻는다. 시뮬레이션(sim/run.sh) 이 떠 있을 때.
#   sim/ask_vlm.sh "앞에 보이는 물체가 뭐야?"
#   sim/ask_vlm.sh "캔이 있으면 위치를 말해줘" > answer.txt
# 로봇을 움직이지는 않는다 (질문·답만). 이미지는 sim/runs/_vlm_last.jpg 에 남는다.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # VLM_MODEL (VLM_MODEL=... sim/ask_vlm.sh 로 준 값이 우선)·실행 방식
URL="$OLLAMA_URL"
MODEL="$VLM_MODEL"
Q="${1:?질문을 따옴표로 주세요. 예) sim/ask_vlm.sh \"앞에 보이는 물체가 뭐야?\"}"
OUT="$HERE/runs/_vlm_last.jpg"
mkdir -p "$HERE/runs"

# 카메라 한 장 → JPEG. CAMERA_TOPIC (기본 /camera/color/image_raw). 이름이 /compressed 로 끝나면 CompressedImage
# (실물은 Wi-Fi 라 압축 영상, sim/say_real.sh). 센서 QoS (best effort) 로 받아 실물 카메라와도 맞는다.
ros_sh "timeout 15 python3 -c \"
import rclpy, cv2, numpy as np, sys
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
topic = sys.argv[1]; comp = topic.endswith('/compressed')
rclpy.init(); n = rclpy.create_node('ask_vlm_snap'); box = []
n.create_subscription(CompressedImage if comp else Image, topic, box.append, qos_profile_sensor_data)
while not box: rclpy.spin_once(n, timeout_sec=0.2)
m = box[-1]
if comp:
    a = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
else:
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a
sys.stdout.buffer.write(cv2.imencode('.jpg', a)[1].tobytes())
\" ${CAMERA_TOPIC:-/camera/color/image_raw}" > "$OUT" || { echo "카메라 이미지를 못 받음 (시뮬레이션·로봇 카메라가 떠 있나? ${CAMERA_TOPIC:-/camera/color/image_raw})" >&2; exit 1; }

start=$(date +%s.%N)
python3 - "$Q" "$OUT" "$MODEL" <<'EOF' | curl -s -m 90 "$URL/api/chat" -d @- | python3 -c "import json,sys; print(json.load(sys.stdin)['message']['content'])"
import base64, json, sys
q, img, model = sys.argv[1:4]
print(json.dumps({'model': model, 'stream': False, 'think': False, 'options': {'temperature': 0},
                  'messages': [{'role': 'user', 'content': q + '\n(로봇 카메라 영상이다. 보이는 물건과 위치를 한국어 한두 문장으로 답해줘)',
                                'images': [base64.b64encode(open(img, 'rb').read()).decode()]}]}))
EOF
echo "($(awk -v a="$start" -v b="$(date +%s.%N)" 'BEGIN {printf "%.1f", b - a}') s, 이미지: $OUT)" >&2
