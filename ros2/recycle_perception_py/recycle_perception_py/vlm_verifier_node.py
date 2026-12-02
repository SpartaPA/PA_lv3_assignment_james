"""VLM 작업 대상 판단 노드.

서비스 /recycle/vlm_check (recycle_interfaces/CheckObject): 물체 위치를 카메라 영상에 투영해 잘라낸 뒤
Ollama 비전 모델에 캔/페트/우유팩/기타 중 무엇인지 묻는다. 모델 원출력은 /recycle/vlm_log 로 남긴다.

회차 기록: /mission/status 의 run_id 와 /mission/instruction 의 지시를 함께 남기고, log_dir 이 있으면
(기본 $LV3_RUN_DIR 또는 ~/lv3_runs, '' 이면 끔) 모델에 보낸 입력 JPEG 를 그대로
<log_dir>/<run_id>/vlm/<순번>_<영상 시각>_<요청>_<답>.jpg 로 (회차당 max_crops_per_run 장까지, 기본 200),
기록을 <log_dir>/<run_id>/vlm_log.jsonl 에 덧붙인다. 회차 밖 요청은 <log_dir>/no_run/. 저장 실패는 경고만 하고
판단 응답은 그대로 돌려준다.

enforce:=false 면 판단을 기록만 하고 항상 통과시킨다 (시뮬레이션의 단순 도형처럼 VLM 이 못 알아볼 때).
"""
import base64
import json
import os
import threading
import time
import urllib.error
import urllib.request

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from recycle_interfaces.msg import MissionStatus
from recycle_interfaces.srv import CheckObject
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
import tf2_geometry_msgs  # noqa: F401  (PointStamped 변환 등록)
import tf2_ros

from recycle_perception_py import vlm_core


class VlmVerifier(Node):
    def __init__(self):
        super().__init__('vlm_verifier')
        self.url = self.declare_parameter('ollama_url', 'http://localhost:11434').value.rstrip('/')
        self.model = self.declare_parameter('model', 'qwen3-vl:4b').value
        self.timeout = float(self.declare_parameter('request_timeout_s', 45.0).value)
        self.keep_alive = self.declare_parameter('keep_alive', '10m').value
        self.enforce = bool(self.declare_parameter('enforce', True).value)
        self.crop_size_m = float(self.declare_parameter('crop_size_m', 0.25).value)
        self.save_dir = os.path.expanduser(self.declare_parameter('save_crops_dir', '').value)
        image_topic = self.declare_parameter('image_topic', '/camera/color/image_raw').value
        compressed = bool(self.declare_parameter('use_compressed', False).value)
        self.image_topic = image_topic + ('/compressed' if compressed else '')
        log_dir = self.declare_parameter('log_dir', vlm_core.default_log_dir()).value
        self.log_dir = os.path.expanduser(log_dir) if log_dir else ''
        self.run_id, self.run_state = '', ''
        self.instructions = {}  # run_id → 지시 원문 (/mission/instruction)
        self.seq = 0
        # 회차당 입력 JPEG 저장 한도 (디스크 보호). 0 = 무제한
        self.max_crops = int(self.declare_parameter('max_crops_per_run', 200).value)
        self.crop_counts = {}
        info_topic = self.declare_parameter('camera_info_topic', '/camera/color/camera_info').value

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.image = None  # (bgr, header)
        self.info = None
        group = ReentrantCallbackGroup()
        if compressed:
            self.create_subscription(CompressedImage, image_topic + '/compressed', self.on_compressed,
                                     qos_profile_sensor_data, callback_group=group)
        else:
            self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data,
                                     callback_group=group)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data, callback_group=group)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.log_pub = self.create_publisher(String, '/recycle/vlm_log', 10)
        self.create_subscription(MissionStatus, '/mission/status', self.on_status, 10, callback_group=group)
        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mission/instruction', self.on_instruction, latched, callback_group=group)
        self.create_service(CheckObject, '/recycle/vlm_check', self.on_check, callback_group=group)
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info(
            f'VLM 판단 준비: {self.model} @ {self.url} ({"판단 적용" if self.enforce else "기록만, 항상 통과"}), '
            f'입력 영상 기록: {self.log_dir or "끔"}')

    def on_status(self, msg):
        with self.lock:
            self.run_id = vlm_core.current_run_id(msg.run_id, msg.run_active)
            self.run_state = msg.state

    def on_instruction(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.instructions[d.get('run_id', '')] = d.get('text', '')

    def on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        with self.lock:
            self.image = (bgr, msg.header)

    def on_compressed(self, msg):
        bgr = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        with self.lock:
            self.image = (bgr, msg.header)

    def on_info(self, msg):
        with self.lock:
            self.info = msg

    def crop(self, position):
        """물체 위치를 최신 영상에 투영해 자른다. ((bgr_crop, box, z, header), '') 또는 (None, 이유)."""
        with self.lock:
            image, info = self.image, self.info
        if image is None or info is None:
            return None, '영상 또는 camera_info 없음'
        bgr, header = image
        frame = info.header.frame_id or header.frame_id
        p = PointStamped()
        p.header.frame_id = position.header.frame_id
        p.point = position.point
        try:  # 최신 TF (물체는 정지해 있으므로 시각 맞춤 불필요)
            cam = self.tf_buffer.transform(p, frame, timeout=rclpy.duration.Duration(seconds=0.5))
        except Exception as e:  # noqa: BLE001
            return None, f'TF 실패: {e}'
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        uv = vlm_core.project((cam.point.x, cam.point.y, cam.point.z), fx, fy, cx, cy)
        if uv is None:
            return None, '물체가 카메라 뒤'
        h, w = bgr.shape[:2]
        box = vlm_core.crop_box(uv[0], uv[1], cam.point.z, fx, w, h, self.crop_size_m)
        if box is None:
            return None, f'물체가 화면 밖 (u={uv[0]:.0f}, v={uv[1]:.0f})'
        u0, v0, u1, v1 = box
        return (bgr[v0:v1, u0:u1].copy(), box, cam.point.z, header), ''

    @staticmethod
    def encode(bgr):
        ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError('JPEG 인코딩 실패')
        return jpg.tobytes()

    def ask(self, jpg):
        body = vlm_core.ollama_request(self.model, base64.b64encode(jpg).decode(), self.keep_alive)
        req = urllib.request.Request(self.url + '/api/chat', data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=self.timeout) as r:
            return json.loads(r.read())['message']['content']

    def on_check(self, request, response):
        t0 = time.monotonic()
        with self.lock:
            self.seq += 1
            seq, run_id, run_state = self.seq, self.run_id, self.run_state
            instruction = self.instructions.get(run_id, '')
        raw, reason, box, jpg, header = '', '', None, None, None
        result, why = self.crop(request.position)
        if result is None:
            label, reason = 'error', why
        else:
            bgr, box, _, header = result
            try:
                jpg = self.encode(bgr)
                raw = self.ask(jpg)
                label, reason = vlm_core.parse_answer(raw)
            except (urllib.error.URLError, OSError, RuntimeError, KeyError, ValueError) as e:
                label, reason = 'error', f'Ollama 호출 실패: {e}'
            if self.save_dir:
                cv2.imwrite(os.path.join(self.save_dir, f'{time.strftime("%Y%m%d_%H%M%S")}_{request.class_name}_'
                                         f'{label}.jpg'), bgr)
        matched = label == request.class_name
        response.answer = label
        response.raw_output = raw
        response.latency_s = time.monotonic() - t0
        response.accepted = matched if self.enforce else True
        response.message = reason if self.enforce else f'기록만 (enforce=false): {reason}'
        if label == 'error':
            response.accepted = False  # 판단 자체를 못 했으면 통과시키지 않는다 (mission 은 재시도)
        image_stamp = header.stamp.sec + header.stamp.nanosec * 1e-9 if header is not None else None
        crop_path = self.save_input(run_id, seq, image_stamp, request.class_name, label, jpg)
        record = vlm_core.log_record(
            seq=seq, stamp=self.get_clock().now().nanoseconds * 1e-9, run_id=run_id, run_state=run_state,
            instruction=instruction, model=self.model, requested=request.class_name, answer=label,
            accepted=response.accepted, enforce=self.enforce, reason=reason, raw_output=raw,
            latency_s=response.latency_s, crop_box=box,
            position=[request.position.point.x, request.position.point.y, request.position.point.z],
            frame=request.position.header.frame_id, image_topic=self.image_topic, image_stamp=image_stamp,
            image_frame=header.frame_id if header is not None else '', crop_path=crop_path)
        line = json.dumps(record, ensure_ascii=False)
        self.log_pub.publish(String(data=line))
        self.append_log(run_id, line)
        log = self.get_logger().info if response.accepted else self.get_logger().warning
        log(f'{request.class_name} → {label} ({response.latency_s:.1f} s) {reason}')
        return response


    def save_input(self, run_id, seq, image_stamp, requested, label, jpg):
        """모델에 보낸 JPEG 를 그대로 회차 폴더에 저장. 저장한 경로 (못 했으면 '')."""
        with self.lock:
            path, err = vlm_core.save_crop(self.log_dir, run_id, seq, image_stamp, requested, label, jpg,
                                           self.crop_counts, self.max_crops)
        if err:
            self.get_logger().warning(f'VLM 입력 영상: {err}')
        return path

    def append_log(self, run_id, line):
        with self.lock:
            err = vlm_core.append_jsonl(self.log_dir, run_id, 'vlm_log.jsonl', line)
        if err:
            self.get_logger().warning(f'VLM {err}')


def main():
    rclpy.init()
    node = VlmVerifier()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
