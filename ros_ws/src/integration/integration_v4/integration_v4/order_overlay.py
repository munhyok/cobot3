"""파지점 서비스 이미지(주황색 원) 위에 실제 자르는 순서 번호를 그린다 (ROS 의존 없음).

grasp_point_detector가 /grasp_service_image에 응답 파지점을 주황색 원으로 그려 발행하면,
코디네이터가 그 원 왼쪽(앞)에 구역 안 누적 절단 순서 '#n'을 붙여 다시 발행한다.
"""

from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

ORDER_COLOR = (0, 165, 255)     # BGR 주황 (탐지기 원과 같은 색)
SKIP_COLOR = (160, 160, 160)    # 중복·계획 불가: 회색
TEXT_COLOR = (255, 255, 255)
FONT = cv2.FONT_HERSHEY_SIMPLEX
FONT_SCALE = 0.6
FONT_THICK = 2
CIRCLE_RADIUS_PX = 9            # 탐지기 SERVICE_RADIUS_PX와 같게
GAP_PX = 4
PAD_PX = 3


def project(xyz_cam: Sequence[float], k: np.ndarray) -> Optional[Tuple[int, int]]:
    """카메라 광학 프레임 3D 점 -> 픽셀 (u, v). 카메라 뒤면 None."""
    x, y, z = (float(v) for v in xyz_cam)
    if z <= 1e-6:
        return None
    return int(round(k[0, 0] * x / z + k[0, 2])), int(round(k[1, 1] * y / z + k[1, 2]))


def draw_order_label(
    img: np.ndarray, uv: Tuple[int, int], text: str, skipped: bool = False
) -> None:
    """파지점 원 왼쪽에 채운 상자 + 글씨를 그린다 (img는 BGR, 제자리 수정)."""
    (tw, th), base = cv2.getTextSize(text, FONT, FONT_SCALE, FONT_THICK)
    u, v = uv
    x1 = u - CIRCLE_RADIUS_PX - GAP_PX
    x0 = x1 - tw - 2 * PAD_PX
    y0 = v - th // 2 - PAD_PX
    y1 = v + th // 2 + base + PAD_PX
    color = SKIP_COLOR if skipped else ORDER_COLOR
    cv2.rectangle(img, (x0, y0), (x1, y1), color, -1)
    cv2.putText(img, text, (x0 + PAD_PX, y1 - base - PAD_PX // 2), FONT, FONT_SCALE,
                TEXT_COLOR, FONT_THICK, cv2.LINE_AA)


def image_to_bgr(height: int, width: int, step: int, encoding: str, data: bytes) -> np.ndarray:
    """sensor_msgs/Image 필드 -> BGR numpy 복사본 (rgb8/bgr8만)."""
    if encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'지원하지 않는 인코딩: {encoding}')
    img = np.frombuffer(data, np.uint8).reshape(height, step)[:, : width * 3]
    img = img.reshape(height, width, 3)
    bgr = img[..., ::-1] if encoding == 'rgb8' else img
    return np.array(bgr, dtype=np.uint8, copy=True, order='C')


def stamp_key_from_berry_id(berry_id: str) -> Optional[Tuple[int, int]]:
    """탐지기 berry_id '{sec}_{nanosec}_{index}' -> (sec, nanosec). 형식이 다르면 None."""
    parts = berry_id.split('_')
    if len(parts) != 3:
        return None
    try:
        return int(parts[0]), int(parts[1])
    except ValueError:
        return None
