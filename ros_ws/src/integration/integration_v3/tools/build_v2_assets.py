#!/usr/bin/env python3
"""zones_v2.yaml에서 Nav2 정적 지도(pgm+yaml)와 구역 시각화 USD 레이어를 만든다.

사용:
  python3 tools/build_v2_assets.py \
      --zones config/zones_v2.yaml \
      --map-out maps/farm_v2 \
      --usd-out ~/Desktop/cobot3/world/1m_test_integration_v2.usda \
      --base-usd ./1m_test_v2.usd

생성 USD는 base-usd를 subLayer로 불러오고 원본은 수정하지 않는다.
"""

import argparse
import math
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from integration_v3.zone_config import load_zone_plan  # noqa: E402

FREE, OCCUPIED = 254, 0

# 1m_test_v2.usd 실측: NovaCarter 시작 위치 (map == Isaac world 로 맞추기 위함)
ROBOT_START_XYZ = (-0.6, -3.46, 0.0)
CAMERA_PRIM = '/World/M0609/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color'
ARTICULATION_PRIM = '/World/NovaCarter/chassis_link'
ZONE_COLORS = ((0.20, 0.45, 0.95), (0.10, 0.75, 0.75))  # 파랑/청록 (딸기 색과 구분)
STOP_COLOR = (0.95, 0.85, 0.10)
ZONE_Z_M = 0.001          # 바닥(z=0) 바로 위, 두께 2 mm
ZONE_THICK_M = 0.002


def build_map(plan, out_prefix: Path) -> None:
    """외곽 벽과 베드 외곽을 점유로 표시한 pgm 지도와 map_server yaml을 쓴다."""
    m = plan.raw['map']
    res = float(m['resolution_m'])
    x0, x1 = float(m['x_min_m']), float(m['x_max_m'])
    y0, y1 = float(m['y_min_m']), float(m['y_max_m'])
    wall = float(m['wall_thickness_m'])
    width = int(round((x1 - x0) / res))
    height = int(round((y1 - y0) / res))

    def occupied(x: float, y: float) -> bool:
        if x < x0 + wall or x > x1 - wall or y < y0 + wall or y > y1 - wall:
            return True
        for ob in m['obstacles']:
            if ob['x_min'] <= x <= ob['x_max'] and ob['y_min'] <= y <= ob['y_max']:
                return True
        return False

    rows = []
    for row in range(height):
        # pgm 첫 행 = 지도 위쪽(최대 y)
        y = y1 - (row + 0.5) * res
        rows.append(bytes(
            OCCUPIED if occupied(x0 + (col + 0.5) * res, y) else FREE
            for col in range(width)
        ))
    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    pgm = out_prefix.with_suffix('.pgm')
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode())
        for r in rows:
            f.write(r)
    out_prefix.with_suffix('.yaml').write_text(
        f'image: {pgm.name}\n'
        'mode: trinary\n'
        f'resolution: {res}\n'
        f'origin: [{x0}, {y0}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n',
        encoding='utf-8',
    )
    print(f'지도: {pgm} ({width}x{height}, {res} m/px)')


def _f(v: float) -> str:
    return f'{v:.4f}'


def _zone_prims(plan) -> str:
    out = []
    for idx, z in enumerate(plan.zones):
        color = ZONE_COLORS[idx % 2]
        cx, cy = (z.x_min + z.x_max) / 2.0, (z.y_min + z.y_max) / 2.0
        lx, ly = z.x_max - z.x_min, z.y_max - z.y_min
        yaw_deg = math.degrees(z.yaw_rad)
        out.append(f'''
        def Xform "{z.zone_id}" (
            doc = "aisle={z.aisle_id} sides={','.join(z.sides)} stop=({z.stop_x:.3f}, {z.stop_y:.3f}, yaw {yaw_deg:.0f} deg)"
        )
        {{
            def Cube "area"
            {{
                double size = 1
                color3f[] primvars:displayColor = [({_f(color[0])}, {_f(color[1])}, {_f(color[2])})]
                float[] primvars:displayOpacity = [0.35]
                bool primvars:doNotCastShadows = true
                double3 xformOp:translate = ({_f(cx)}, {_f(cy)}, {_f(ZONE_Z_M)})
                float3 xformOp:scale = ({_f(lx - 0.02)}, {_f(ly - 0.02)}, {_f(ZONE_THICK_M)})
                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
            }}
            def Cylinder "stop"
            {{
                double radius = 0.05
                double height = 0.004
                token axis = "Z"
                color3f[] primvars:displayColor = [({_f(STOP_COLOR[0])}, {_f(STOP_COLOR[1])}, {_f(STOP_COLOR[2])})]
                bool primvars:doNotCastShadows = true
                double3 xformOp:translate = ({_f(z.stop_x)}, {_f(z.stop_y)}, {_f(ZONE_Z_M + 0.002)})
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
            def Cube "heading"
            {{
                double size = 1
                color3f[] primvars:displayColor = [({_f(STOP_COLOR[0])}, {_f(STOP_COLOR[1])}, {_f(STOP_COLOR[2])})]
                bool primvars:doNotCastShadows = true
                double3 xformOp:translate = ({_f(z.stop_x + 0.10 * math.cos(z.yaw_rad))}, {_f(z.stop_y + 0.10 * math.sin(z.yaw_rad))}, {_f(ZONE_Z_M + 0.002)})
                float3 xformOp:rotateXYZ = (0, 0, {_f(yaw_deg)})
                float3 xformOp:scale = (0.12, 0.02, 0.004)
                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ", "xformOp:scale"]
            }}
        }}''')
    return ''.join(out)


def build_usd(plan, usd_out: Path, base_usd: str) -> None:
    """원본 맵을 subLayer로 두고 구역 시각화와 ROS 보완 노드를 더한 레이어를 쓴다."""
    sx, sy, sz = ROBOT_START_XYZ
    usd_cfg = plan.raw.get('usd', {})
    raise_m = float(usd_cfg.get('farm_raise_m', 0.0))
    gripper = usd_cfg.get('gripper_usd', '')
    # 그리퍼 교체: 더 강한 레이어의 명시적 references가 원본 참조를 대체함
    gripper_meta = f'''(
        references = @{gripper}@
    )
    ''' if gripper else ''
    text = f'''#usda 1.0
(
    doc = """{Path(base_usd).name} 위에 구역 시각화와 ROS 보완 노드를 더하는 레이어 (원본 미수정).
- /World/ZoneViz: 구역(반투명 판)·정지 위치(노란 원판)·진행 방향(노란 막대). 물리·충돌 없음, 그림자 없음.
  끄려면 ZoneViz 가시성만 끄면 된다.
- PublishMapTF: map -> odom 을 로봇 시작 위치({sx}, {sy})로 보정 (map 좌표 = Isaac world 좌표).
- PublishCameraTF: /tf m0609_base -> camera_color_optical_frame (팔 자세를 따라 매 틱).
- PublishCameraInfo: camera/color/camera_info.
- PublishJointState: joint_states.
- PublishRGB / PublishDepth: useSystemTime = true (영상 시각을 TF와 같은 시스템 시간으로).
- /World/Farm: 베드 전체 z +{raise_m} m.
- /World/M0609: 그리퍼 에셋 교체 ({gripper or '원본 유지'}).
생성: integration_v3/tools/build_v2_assets.py (zones_v2.yaml 기준)"""
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    subLayers = [
        @{base_usd}@
    ]
)

over "World"
{{
    def Scope "ZoneViz"
    {{{_zone_prims(plan)}
    }}

    over "Farm"
    {{
        double3 xformOp:translate = (0, 0, {raise_m})
    }}

    over "M0609" {gripper_meta}{{
        over "base_link"
        {{
            def Xform "m0609_base"
            {{
            }}
        }}

        over "angle_bracket"
        {{
            over "realsense_d455"
            {{
                # 문혁 prismatic_nipper USD 원본 상단(+Y) 정위치 (하위 1m_test_v2.usd의 -Y/-25도 오버라이드 무효화)
                double3 xformOp:translate = (0, 0.045, 0.05)
                float3 xformOp:rotateZYX = (-90, 0, -90)
                float3 xformOp:scale = (1, 1, 1)
                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZYX", "xformOp:scale"]

                over "RSD455"
                {{
                    over "Camera_OmniVision_OV9782_Color"
                    {{
                        # USD 카메라(-Z 전방, +Y 위) -> ROS 광학 프레임(+Z 전방, +Y 아래): X축 180도
                        def Xform "camera_color_optical_frame"
                        {{
                            quatd xformOp:orient = (0, 1, 0, 0)
                            uniform token[] xformOpOrder = ["xformOp:orient"]
                        }}
                    }}
                }}
            }}
        }}
    }}

    over "ROS2_Bridge"
    {{
        over "PublishMapTF"
        {{
            custom double3 inputs:translation = ({sx}, {sy}, {sz})
        }}

        over "PublishRGB"
        {{
            custom bool inputs:useSystemTime = true
        }}

        over "PublishDepth"
        {{
            custom bool inputs:useSystemTime = true
        }}

        def OmniGraphNode "PublishCameraTF"
        {{
            token node:type = "isaacsim.ros2.bridge.ROS2PublishTransformTree"
            int node:typeVersion = 1
            custom uint inputs:execIn
            prepend uint inputs:execIn.connect = </World/ROS2_Bridge/OnPlaybackTick.outputs:tick>
            custom rel inputs:parentPrim = </World/M0609/base_link/m0609_base>
            custom rel inputs:targetPrims = <{CAMERA_PRIM}/camera_color_optical_frame>
            custom double inputs:timeStamp
            prepend double inputs:timeStamp.connect = </World/ROS2_Bridge/ReadSysTime.outputs:systemTime>
            custom string inputs:topicName = "tf"
        }}

        def OmniGraphNode "PublishCameraInfo"
        {{
            token node:type = "isaacsim.ros2.bridge.ROS2CameraInfoHelper"
            int node:typeVersion = 1
            custom uint inputs:execIn
            prepend uint inputs:execIn.connect = </World/ROS2_Bridge/RgbRenderProduct.outputs:execOut>
            custom token inputs:renderProductPath
            prepend token inputs:renderProductPath.connect = </World/ROS2_Bridge/RgbRenderProduct.outputs:renderProductPath>
            custom string inputs:frameId = "camera_color_optical_frame"
            custom string inputs:topicName = "camera/color/camera_info"
            custom bool inputs:useSystemTime = true
        }}

        def OmniGraphNode "PublishJointState"
        {{
            token node:type = "isaacsim.ros2.bridge.ROS2PublishJointState"
            int node:typeVersion = 1
            custom uint inputs:execIn
            prepend uint inputs:execIn.connect = </World/ROS2_Bridge/OnPlaybackTick.outputs:tick>
            custom rel inputs:targetPrim = <{ARTICULATION_PRIM}>
            custom double inputs:timeStamp
            prepend double inputs:timeStamp.connect = </World/ROS2_Bridge/ReadSysTime.outputs:systemTime>
            custom string inputs:topicName = "joint_states"
        }}
    }}
}}
'''
    usd_out.parent.mkdir(parents=True, exist_ok=True)
    usd_out.write_text(text, encoding='utf-8')
    print(f'USD: {usd_out} (구역 {len(plan.zones)}개)')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--zones', required=True)
    parser.add_argument('--map-out', required=True, help='확장자 없는 출력 경로 (예: maps/farm_v2)')
    parser.add_argument('--usd-out', required=True)
    parser.add_argument('--base-usd', default='./1m_test_v2.usd',
                        help='usd-out 기준 상대 경로로 쓸 원본 맵')
    args = parser.parse_args()
    plan = load_zone_plan(args.zones)
    build_map(plan, Path(args.map_out))
    build_usd(plan, Path(os.path.expanduser(args.usd_out)), args.base_usd)


if __name__ == '__main__':
    main()
