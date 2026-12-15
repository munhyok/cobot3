"""sensor_msgs/Image <-> numpy 변환과 숙도·투영 공용 함수 (scan_grasp 세 노드가 같이 쓴다).

perception/grasp_point_detector.py 에서 옮겨 적었다 (원래 파일은 그대로 둔다).
cv_bridge 없이 변환한다: .venv 의 numpy 2 와 충돌하지 않게.
"""
import numpy as np
from sensor_msgs.msg import Image

DEPTH_SCALE = {'32FC1': 1.0, '16UC1': 0.001}  # 깊이 인코딩 -> m 배율 (16UC1 은 mm)
RGB_TO_BGR = {'rgb8': True, 'bgr8': False}     # Ultralytics 는 numpy 입력을 BGR 로 본다
RIPE_CLASS = 0                                 # 모델 클래스 0 = ripe, 1 = unripe


def image_to_numpy(msg: Image) -> np.ndarray:
    """sensor_msgs/Image -> numpy. 컬러는 BGR, 깊이는 원래 dtype (32FC1 float32, 16UC1 uint16)."""
    if msg.encoding in RGB_TO_BGR:
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = img[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        return img[..., ::-1] if RGB_TO_BGR[msg.encoding] else img
    dtype = np.float32 if msg.encoding == '32FC1' else np.uint16
    item = np.dtype(dtype).itemsize
    img = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // item)
    return img[:, : msg.width]


def numpy_to_image(img: np.ndarray, header) -> Image:
    """BGR numpy -> sensor_msgs/Image (bgr8)."""
    h, w = img.shape[:2]
    return Image(header=header, height=h, width=w, encoding='bgr8', is_bigendian=0,
                 step=w * 3, data=np.ascontiguousarray(img).tobytes())


def ripeness_of(d: dict) -> float:
    """숙도 점수 0 ~ 1 (임시 정의): ripe 면 신뢰도, unripe 면 1 - 신뢰도. 숙도 회귀 모델이 생기면 바꾼다."""
    return d['conf'] if d['cls'] == RIPE_CLASS else 1.0 - d['conf']


def project(xyz_cam, k: np.ndarray) -> tuple:
    """카메라(광학 프레임) 3D 점 -> 이미지 픽셀 (u, v)."""
    x, y, z = xyz_cam
    return int(round(k[0, 0] * x / z + k[0, 2])), int(round(k[1, 1] * y / z + k[1, 2]))
