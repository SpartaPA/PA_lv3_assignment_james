"""ROS 카메라 메시지 -> RGB uint8 배열 (H, W, 3). 메시지 필드만 써서 ROS 없이 시험한다 (test_ros_image.py)."""
import io
import numpy as np
from PIL import Image as PILImage


def raw_rgb(im):
    """sensor_msgs/Image (rgb8·bgr8, 행 끝 여백 허용) -> RGB. ros_policy.py 의 원래 변환 그대로."""
    if im.encoding not in ('rgb8','bgr8'):raise ValueError(f'Unsupported RGB encoding {im.encoding}')
    rgb=np.frombuffer(im.data,np.uint8).reshape(im.height,im.step)[:,:im.width*3].reshape(im.height,im.width,3)
    return rgb if im.encoding=='rgb8' else rgb[:,:,::-1]


def compressed_rgb(msg):
    """compressed_image_transport 의 sensor_msgs/CompressedImage (format 예: 'rgb8; jpeg compressed bgr8') -> RGB.
    플러그인은 컬러 영상을 bgr8 로 바꾼 뒤 cv::imencode 하므로 파일 자체는 색이 맞는 표준 JPEG/PNG 다.
    PIL 은 바로 RGB 로 푼다 (cv2.imdecode 는 BGR 을 내므로 [:,:,::-1] 이 필요 — 여기서는 cv2 를 쓰지 않는다).
    compressedDepth(깊이 PNG)는 컬러가 아니라 거부한다."""
    fmt=msg.format.lower()
    if 'compresseddepth' in fmt or not ('jpeg' in fmt or 'jpg' in fmt or 'png' in fmt):
        raise ValueError(f'Unsupported compressed format {msg.format!r}')
    with PILImage.open(io.BytesIO(bytes(msg.data))) as img:return np.asarray(img.convert('RGB'))
