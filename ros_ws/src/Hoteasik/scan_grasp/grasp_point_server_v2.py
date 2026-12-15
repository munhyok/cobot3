"""파지점 노드 v2: grasp_point_server.py 와 같고, 파지점만 grasp_v2 (꼭지에서 고정 거리) 로 구한다.

grasp_point_server.py 는 고치지 않는다. 그 모듈이 쓰는 add_grasps 를 pipeline_v2 의 것으로 바꿔 끼운 뒤
같은 노드를 띄운다 (노드 이름·파라미터·서비스·토픽 모두 v1 과 같다: v1 과 동시에 띄우지 않는다).

파지 이미지 (grasp_service_image) 도 바꿔 끼운다: v1 의 주황 파지점 원·좌표에 더해
응답 딸기마다 줄기 점 (초록 S)·꼭지 (분홍 C) 와 그 사이 선 (노랑) 을 그린다. 파지점은 이 선 위에 있다.

실행 (scan_grasp/.venv, README "준비" 후: /opt/ros/jazzy·ros_ws/install source):
  .venv/bin/python grasp_point_server_v2.py --ros-args -p use_sim_time:=true
"""
import cv2
import numpy as np

import grasp_point_server
from grasp_point_server import TEXT_OFFSET_PX, TEXT_SCALE
import pipeline_v2
from pipeline import CALYX, STEM
from ros_image import image_to_numpy, numpy_to_image

# 줄기 점·꼭지 표시 (색은 BGR)
STEM_COLOR = (0, 255, 0)        # 초록
CALYX_COLOR = (255, 0, 255)     # 분홍
LINE_COLOR = (0, 255, 255)      # 노랑
POINT_RADIUS_PX = 4
LINE_THICKNESS_PX = 1

_draw_v1 = grasp_point_server.GraspPointServer._draw


def draw_stem_calyx(img: np.ndarray, targets: list) -> None:
    """img (BGR) 위에 딸기마다 줄기 점–꼭지 선과 두 점을 그린다. 키포인트가 없는 딸기는 건너뛴다."""
    for d in targets:
        kp = d.get('kpts')
        if kp is None:
            continue
        stem = tuple(int(round(v)) for v in kp[STEM])
        calyx = tuple(int(round(v)) for v in kp[CALYX])
        cv2.line(img, stem, calyx, LINE_COLOR, LINE_THICKNESS_PX, cv2.LINE_AA)
        for (u, v), color, label in ((stem, STEM_COLOR, 'S'), (calyx, CALYX_COLOR, 'C')):
            cv2.circle(img, (u, v), POINT_RADIUS_PX, color, -1)
            cv2.putText(img, label, (u - POINT_RADIUS_PX - TEXT_OFFSET_PX, v), cv2.FONT_HERSHEY_SIMPLEX,
                        TEXT_SCALE, color, 1, cv2.LINE_AA)


def draw_v2(self, rgb, k, targets):
    """줄기 점·꼭지를 먼저 그리고, 그 위에 v1 의 주황 파지점 원·좌표를 그린다."""
    img = image_to_numpy(rgb).copy()
    draw_stem_calyx(img, targets)
    return _draw_v1(self, numpy_to_image(img, rgb.header), k, targets)


grasp_point_server.add_grasps = pipeline_v2.add_grasps  # _compute 가 이 이름으로 부른다
grasp_point_server.GraspPointServer._draw = draw_v2     # _compute 가 self._draw 로 부른다


def main(args=None):
    grasp_point_server.main(args)


if __name__ == '__main__':
    main()
