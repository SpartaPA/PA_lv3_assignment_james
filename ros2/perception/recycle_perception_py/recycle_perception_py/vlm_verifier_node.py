"""VLM 작업 대상 판단 노드.

서비스 /recycle/vlm_check (recycle_interfaces/CheckObject): 물체 위치를 카메라 영상에 투영해 잘라낸 뒤
Ollama 비전 모델에 캔/페트/우유팩/기타 중 무엇인지 묻는다. 모델 원출력은 /recycle/vlm_log 로 남긴다.

회차 기록: /mission/status 의 run_id 와 /mission/instruction 의 지시를 함께 남기고, log_dir 이 있으면
(기본 $LV3_RUN_DIR 또는 ~/lv3_runs, '' 이면 끔) 모델에 보낸 입력 JPEG 를 그대로
<log_dir>/<run_id>/vlm/<순번>_<영상 시각>_<요청>_<답>.jpg 로 (회차당 max_crops_per_run 장까지, 기본 200),
기록을 <log_dir>/<run_id>/vlm_log.jsonl 에 덧붙인다. 회차 밖 요청은 <log_dir>/no_run/. 저장 실패는 경고만 하고
판단 응답은 그대로 돌려준다.

enforce:=false 면 판단을 기록만 하고 항상 통과시킨다 (시뮬레이션의 단순 도형처럼 VLM 이 못 알아볼 때).

서비스 /recycle/vlm_select (recycle_interfaces/SelectTarget): Nav 로 물품에 가기 전 대상 선택.
mission 이 반사 필터를 통과한 후보를 보내면 후보마다 번호 상자를 최신 컬러 영상에 그려 (set-of-mark)
지시에 맞는 번호 하나를 고르게 하거나 ambiguous · absent 로 답하게 한다. 답을 읽을 수 없으면 error
(mission 은 보류). enforce 와 관계없이 그대로 돌려준다 (선택은 "기록만" 으로 통과시키지 않는다).
문구·모델·seed 는 perception.yaml 의 select_* (문구는 그 한 곳에만. 비어 있으면 모든 선택이 error → 보류).
요청의 capture_stamp 에 가장 가까운 컬러 영상(최근 select_image_buffer 장)과 그 시각의 TF 로 상자를 그린다.
기록은 /recycle/vlm_log 에 type=select 로 (채점은 mission run_log 의 vlm_select 기록만 쓴다), 표시 영상은
<log_dir>/<run_id>/vlm/<순번>_<시각>_select_<답>.jpg 와 /recycle/vlm_select_image/compressed.
"""
import base64
import collections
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
from recycle_interfaces.srv import CheckObject, SelectTarget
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
        self.tf_timeout = float(self.declare_parameter('tf_timeout_s', 0.5).value)
        # 대상 선택 (set-of-mark). 문구·설명은 perception.yaml 에만 (코드 기본값 없음)
        dp = self.declare_parameter
        self.select_model = dp('select_model', '').value or self.model
        self.select_prompt = dp('select_prompt', '').value
        self.select_wall_note = dp('select_wall_note', '').value
        self.select_all_text = dp('select_all_text', '').value
        self.select_seed = int(dp('select_seed', 0).value)
        self.select_box_m = float(dp('select_box_size_m', 0.20).value)
        self.select_min_px = int(dp('select_box_min_px', 40).value)
        self.select_max_px = int(dp('select_box_max_px', 300).value)
        self.select_color = [int(c) for c in dp('select_box_color_bgr', [0, 255, 255]).value]
        self.select_font = float(dp('select_font_scale', 0.8).value)
        self.select_jpeg_q = int(dp('select_jpeg_quality', 90).value)
        self.select_tol = float(dp('select_stamp_tolerance_s', 0.1).value)
        select_service = dp('select_service', '/recycle/vlm_select').value
        self.select_error = vlm_core.check_prompt(self.select_prompt)
        try:
            self.class_text = vlm_core.parse_class_text(dp('select_class_text', ['']).value)
        except ValueError as e:
            self.class_text, self.select_error = {}, self.select_error or str(e)
        if self.select_error:
            self.get_logger().error(f'대상 선택 설정 오류 — 모든 선택을 error (보류) 로 답함: {self.select_error}')
        self.images = collections.deque(maxlen=max(1, int(dp('select_image_buffer', 30).value)))
        self.model_digest = self.fetch_digest()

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
        self.select_image_pub = self.create_publisher(CompressedImage, '/recycle/vlm_select_image/compressed', 10)
        self.create_subscription(MissionStatus, '/mission/status', self.on_status, 10, callback_group=group)
        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mission/instruction', self.on_instruction, latched, callback_group=group)
        self.create_service(CheckObject, '/recycle/vlm_check', self.on_check, callback_group=group)
        self.create_service(SelectTarget, select_service, self.on_select, callback_group=group)
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info(
            f'VLM 판단 준비: {self.model} @ {self.url} ({"판단 적용" if self.enforce else "기록만, 항상 통과"}), '
            f'영상: {self.image_topic}, 입력 영상 기록: {self.log_dir or "끔"}')

    def on_status(self, msg):
        with self.lock:
            self.run_id = vlm_core.current_run_id(msg.run_id, msg.run_active)
            self.run_state = vlm_core.run_state(msg.state, msg.task, msg.action)  # 'Task/ACTION'

    def on_instruction(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.instructions[d.get('run_id', '')] = d.get('text', '')

    def keep_image(self, bgr, header):
        with self.lock:
            self.image = (bgr, header)
            self.images.append((header.stamp.sec + header.stamp.nanosec * 1e-9, bgr, header))

    def on_image(self, msg):
        self.keep_image(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), msg.header)

    def on_compressed(self, msg):
        self.keep_image(self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8'), msg.header)

    def fetch_digest(self):
        """Ollama 모델 digest (/api/tags, 시작 때 한 번). 못 구하면 '' (기록은 null)."""
        try:
            with urllib.request.urlopen(self.url + '/api/tags', timeout=5.0) as r:
                digest = vlm_core.model_digest(json.loads(r.read()), self.select_model)
        except (urllib.error.URLError, OSError, ValueError) as e:
            self.get_logger().warning(f'Ollama 모델 digest 를 못 구함 (기록 null): {e}')
            return ''
        if not digest:
            self.get_logger().warning(f'Ollama 에 {self.select_model} 없음 — digest 기록 null')
        return digest

    def on_info(self, msg):
        with self.lock:
            self.info = msg

    # /recycle/vlm_check (REOBSERVE 의 종류 확인, mission use_vlm=true 일 때). 266c48b 에서 메서드만 지워져
    # 서비스 등록이 없는 메서드를 가리켜 노드가 시작하자마자 죽던 것을 되살림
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
        # rclpy 는 호출 위치마다 심각도를 기억해 같은 줄에서 info↔warning 을 바꾸면 예외 → 위치를 나눈다
        msg = f'{request.class_name} → {label} ({response.latency_s:.1f} s) {reason}'
        if response.accepted:
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)
        return response

    def crop(self, position):
        """물체 위치를 최신 영상(촬영 시각 TF)에 투영해 자른다. ((bgr_crop, box, z, header), '') 또는 (None, 이유)."""
        with self.lock:
            image, info = self.image, self.info
        if image is None or info is None:
            return None, '영상 또는 camera_info 없음'
        bgr, header = image
        frame = info.header.frame_id or header.frame_id
        p = PointStamped()
        p.header.frame_id = position.header.frame_id
        p.point = position.point
        # 물체는 정지해 있지만 손목 카메라는 움직이므로 영상 촬영 시각의 TF 로 투영
        # (position.header.frame_id 가 odom·map 처럼 고정 프레임이어야 함)
        p.header.stamp = header.stamp
        try:
            cam = self.tf_buffer.transform(p, frame, timeout=rclpy.duration.Duration(seconds=self.tf_timeout))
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
    def encode(bgr, quality=90):
        ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
        if not ok:
            raise RuntimeError('JPEG 인코딩 실패')
        return jpg.tobytes()

    def ask(self, jpg):
        return self.post_chat(vlm_core.ollama_request(self.model, base64.b64encode(jpg).decode(), self.keep_alive))

    def post_chat(self, body):
        req = urllib.request.Request(self.url + '/api/chat', data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=self.timeout) as r:
            return json.loads(r.read())['message']['content']

    def mark_candidates(self, bgr, header, info, request):
        """후보마다 번호 상자 (영상 촬영 시각의 TF). ([(id, box)], [id 그리지 못함], [(id, class)])"""
        frame = info.header.frame_id or header.frame_id
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        h, w = bgr.shape[:2]
        marks, missing, labels = [], [], []
        for c in request.candidates:
            uv, z = None, 0.0
            p = PointStamped()
            p.header.frame_id = request.frame_id
            p.header.stamp = header.stamp  # 촬영 시각의 TF
            p.point = c.position
            try:
                cam = self.tf_buffer.transform(p, frame, timeout=rclpy.duration.Duration(seconds=self.tf_timeout))
                uv = vlm_core.project((cam.point.x, cam.point.y, cam.point.z), fx, fy, cx, cy)
                z = cam.point.z
            except Exception as e:  # noqa: BLE001  (탐지 상자가 있으면 그것으로 그린다)
                self.get_logger().warning(f'대상 선택: 후보 {c.id} 촬영 시각 TF 실패: {e}')
            box = vlm_core.mark_box((c.u_min, c.v_min, c.u_max, c.v_max), uv, z, fx, w, h, self.select_box_m,
                                    self.select_min_px, self.select_max_px)
            if box is None:
                missing.append(c.id)
            else:
                marks.append((c.id, box))
                labels.append((c.id, c.class_name))
        return marks, missing, labels

    def on_select(self, request, response):
        """대상 선택. 어떤 예외도 error 응답으로 (mission 은 보류)."""
        t0 = time.monotonic()
        with self.lock:
            self.seq += 1
            seq, run_id, run_state = self.seq, self.run_id, self.run_state
            info = self.info
            instruction = request.instruction or self.instructions.get(run_id, '')
            images = list(self.images)
        run_id = request.run_id or run_id
        st = {'raw': '', 'prompt': '', 'marks': [], 'missing': [], 'jpg': None, 'header': None, 'path': ''}
        try:
            verdict, sel, reason = self.select(request, instruction, info, images, run_id, seq, st)
        except Exception as e:  # noqa: BLE001  (판단을 못 하면 보류: 노드가 죽거나 빈 응답을 내지 않게)
            verdict, sel, reason = 'error', -1, f'대상 선택 처리 오류: {type(e).__name__}: {e}'
        header = st['header']
        response.verdict = verdict
        response.selected_id = int(sel) if verdict == 'select' else -1
        response.reason = reason
        response.raw_output = st['raw']
        response.model = self.select_model
        response.model_digest = self.model_digest
        response.prompt_sha256 = vlm_core.sha256_hex(st['prompt']) if st['prompt'] else ''
        response.image_sha256 = vlm_core.sha256_hex(st['jpg']) if st['jpg'] is not None else ''
        options = vlm_core.select_options(self.select_model, self.select_seed, self.keep_alive)
        response.request_options = json.dumps(options, ensure_ascii=False, sort_keys=True)
        if header is not None:
            response.image_stamp = header.stamp
        response.marked_ids = [int(i) for i, _ in st['marks']]
        response.not_in_view_ids = [int(i) for i in st['missing']]
        response.image_path = st['path']
        response.latency_s = time.monotonic() - t0
        image_stamp = header.stamp.sec + header.stamp.nanosec * 1e-9 if header is not None else None
        cap = request.capture_stamp
        record = {
            'type': 'select', 'seq': seq, 'stamp': self.get_clock().now().nanoseconds * 1e-9, 'run_id': run_id or '',
            'run_state': run_state or '', 'instruction': instruction, 'model': self.select_model,
            'model_digest': self.model_digest or None, 'prompt': st['prompt'], 'prompt_sha256': response.prompt_sha256,
            'request_options': options, 'image_sha256': response.image_sha256,
            'requested': list(request.requested_classes), 'frame': request.frame_id,
            'capture_stamp': cap.sec + cap.nanosec * 1e-9,
            # 반사 필터 기록 (mission 이 보낸 값). 채점·재계산은 mission run_log 의 vlm_select (final_action) 를 쓴다
            'candidates_in': int(request.candidates_in) or len(request.candidates),
            'candidates_kept': len(request.candidates),
            'dropped': [{'id': int(i), 'reason': r} for i, r in zip(request.dropped_ids, request.dropped_reasons)],
            'candidates': [{'id': c.id, 'class': c.class_name, 'score': c.score, 'observations': c.observations,
                            'position': [c.position.x, c.position.y, c.position.z],
                            'box': [c.u_min, c.v_min, c.u_max, c.v_max]} for c in request.candidates],
            'marks': [{'id': i, 'box': list(b)} for i, b in st['marks']],
            'not_in_view_ids': list(response.not_in_view_ids),
            'vlm_verdict': verdict, 'vlm_hold_reason': vlm_core.hold_reason(verdict),
            'selected_id': response.selected_id, 'reason': reason, 'raw_output': st['raw'],
            'latency_s': response.latency_s, 'image_topic': self.image_topic, 'image_stamp': image_stamp,
            'image_frame': header.frame_id if header is not None else '', 'image_path': st['path'],
        }
        line = json.dumps(record, ensure_ascii=False)
        self.log_pub.publish(String(data=line))
        self.append_log(run_id, line)
        msg = (f'대상 선택 → {verdict} {sel if verdict == "select" else ""} ({response.latency_s:.1f} s, 후보 '
               f'{len(st["marks"])} 그림 / {len(st["missing"])} 못 그림) {reason}')
        if verdict == 'select':  # 심각도별로 호출 위치를 나눔 (위 check 와 같은 이유)
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)
        return response

    def select(self, request, instruction, info, images, run_id, seq, st):
        """대상 선택 본체. (verdict, id, reason). st 에 기록할 중간값을 채운다."""
        if self.select_error:
            return 'error', -1, self.select_error
        cap = request.capture_stamp.sec + request.capture_stamp.nanosec * 1e-9
        picked = vlm_core.pick_image(images, cap, self.select_tol)
        if info is None or picked is None:
            near = min((abs(e[0] - cap) for e in images), default=None)
            return 'error', -1, (f'촬영 시각 {cap:.3f} 의 컬러 영상 없음 (가장 가까운 차이 '
                                 f'{"없음" if near is None else f"{near:.3f} s"}, 허용 {self.select_tol} s) 또는 camera_info 없음')
        _, bgr, header = picked
        st['header'] = header
        st['marks'], st['missing'], labels = self.mark_candidates(bgr, header, info, request)
        st['prompt'] = vlm_core.build_select_prompt(
            self.select_prompt, instruction, list(request.requested_classes), labels, self.class_text,
            self.select_wall_note, self.select_all_text)
        marked = vlm_core.draw_marks(bgr, st['marks'], self.select_color, self.select_font)
        st['jpg'] = self.encode(marked, self.select_jpeg_q)
        # 모델에 보내는 영상 그대로 저장·발행 (bag 재현). 평가 회차는 실패하면 판단하지 않는다
        st['path'], err = vlm_core.save_select_image(
            self.log_dir, run_id, vlm_core.select_filename(seq, cap, 'q'), st['jpg'])
        try:
            msg = CompressedImage()
            msg.header = header
            msg.format = 'jpeg'
            msg.data = st['jpg']
            self.select_image_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            err = err or f'표시 영상 발행 실패: {e}'
        if err:
            self.get_logger().warning(f'VLM 대상 선택 영상: {err}')
            if request.require_image_record:
                return 'error', -1, f'평가 회차인데 표시 영상 기록 실패: {err}'
        try:
            raw = self.post_chat(vlm_core.ollama_select_request(
                self.select_model, st['prompt'], base64.b64encode(st['jpg']).decode(), self.select_seed,
                self.keep_alive))
        except (urllib.error.URLError, OSError, KeyError, ValueError, TypeError) as e:
            return 'error', -1, f'Ollama 호출 실패: {e}'
        st['raw'] = raw
        return vlm_core.parse_select(raw, [i for i, _ in st['marks']])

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
