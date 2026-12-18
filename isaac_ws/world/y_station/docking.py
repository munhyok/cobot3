"""적재 로봇의 교환대 도킹 제어. 판단 코드는 2026-12-14 에 ROS 패키지로 옮겼다:
    ros_ws/src/djshs2017/strawberry_transport/strawberry_transport/core/docking.py

이 파일은 그것을 그대로 다시 내보낸다 (Isaac 데모·test_y_station.py 가 쓰던 이름 그대로).
dock_error 만 여기 것을 쓴다: 덱 치수(mir_deck_conveyor.DeckModuleSpec)에서 도킹 지점 위치를 구한다.
"""

from __future__ import annotations

import os
import sys

import numpy as np

import mir_deck_conveyor as md

_PKG = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "ros_ws", "src", "djshs2017",
                                    "strawberry_transport"))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from strawberry_transport.core import docking as _core  # noqa: E402
from strawberry_transport.core.docking import (  # noqa: E402,F401
    DECK_OFFSET,
    DiffDriveModel,
    DockConfig,
    DockingController,
    DockState,
    deck_point,
    dock_frame,
    line_cmd,
    run_docking,
    wheel_speeds,
    wrap,
)


def dock_error(base_xy_yaw, dock_pos, dock_yaw_deg: float, spec: md.DeckModuleSpec = md.DeckModuleSpec()) -> np.ndarray:
    """MiR250 base_link 의 월드 자세 (x, y, yaw[rad]) → 도킹 오차 (ex, ey [m], eyaw [rad]). 덱 치수는 spec 에서."""
    bx, by = md.mir_base_xy(spec)  # 교환대 좌표에서 본 base_link → 부호를 뒤집으면 base_link 에서 본 도킹 지점
    return _core.dock_error(base_xy_yaw, dock_pos, dock_yaw_deg, (-bx, -by))
