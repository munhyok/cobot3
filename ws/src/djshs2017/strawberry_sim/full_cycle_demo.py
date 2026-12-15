"""전체 흐름 한 번: 수확 → 적재 → 이동 → 도킹 → 상자 교환 → 복귀 → (새 상자에 다시 적재).

    /media/djshs2017/isaacsim/isaac-sim-5.1.0/python.sh full_cycle_demo.py              # 화면 있음
    /media/djshs2017/isaacsim/isaac-sim-5.1.0/python.sh full_cycle_demo.py --headless   # 화면 없이, 결과는 터미널

이 파일은 실행 설정만 정한다. 실제 일은 world/y_station/isaac_y_station_demo.py 가 한다:
    수확·놓기   : ws/src/djshs2017/strawberry_place (isaac/place_isaac.py + core)   — 수확 로봇 팔, 문혁 딸기 지그
    이동·복귀   : ws/src/djshs2017/strawberry_transport (도로 지도 경로 계획, 구간 예약, 길 따라가기)
    도킹·교환   : world/y_station (docking.py, y_station_sim.py)
장면은 팀 월드 world/1m_test_v2_ystation.usd 이고, 수확 로봇은 world/robot/novacarter_m0609_mounted.usd 를 이 실행에서만 넣는다.

옵션: --harvester X Y [YAW] (기본 0 -0.06 = 통로2), --harvest all|N (출발 전 딸기 수, 기본 all = 팔이 닿는 딸기 전부. 다 땄거나 상자가 가득 차면 출발),
--harvest-after M (복귀 뒤 딸 수, 기본 auto = 닿는 딸기의 1/3).
--scene 4bed: 4베드 5 m 하우스(world/longbed_4bed_ystation.usd, build_longbed.py 로 생성)에서, 수확 로봇 길을 격자로 넓힌 도로 지도로 달린다 (기본 1m).
--loaders 2: 적재 로봇 2대(수확 로봇 앞 A, 뒤 B)가 교대로 교환하러 다녀온다 (팔은 쉬지 않고 남은 쪽 상자에 놓는다).
--style matte-black: 로봇을 무광 블랙 + 포인트 색으로 칠한다 (이 실행에서만).
그 밖의 옵션은 isaac_y_station_demo.py 로 그대로 넘어간다.
"""

from __future__ import annotations

import runpy
import sys
from pathlib import Path

REPO = next(p for p in Path(__file__).resolve().parents if (p / "world" / "y_station").is_dir())
DEMO = REPO / "world" / "y_station" / "isaac_y_station_demo.py"

ROADS = REPO / "ws" / "src" / "djshs2017" / "strawberry_transport" / "config"
SCENES = {
    "1m": [("--usd", [str(REPO / "world" / "1m_test_v2_ystation.usd")]), ("--harvester", ["0", "-0.06"])],
    # 4베드 5 m 하우스 + 교환대 (build_longbed.py 가 만든다. 기준 = 문혁님 통합 월드 베이스, zones_mir250_4bed.yaml).
    # 수확 로봇은 통합 구역 aisle1_z3 의 정지점 (2.117, 1.92) 에서 동쪽(+X)을 본다 → 팔 왼쪽 = Row_03.
    # 줄기는 베드 앞면(y 2.7265)에서 0.0813 앞 = 팔에서 0.725 (1m 장면과 같은 간격)
    "4bed": [("--usd", [str(REPO / "world" / "longbed_4bed_ystation.usd")]), ("--harvester", ["2.117", "1.92"]),
             ("--roads", [str(ROADS / "roads_longbed_4bed.yaml")]), ("--stem-reach", ["0.725"])],
}

argv = sys.argv[1:]
scene = "1m"
if "--scene" in argv:
    i = argv.index("--scene")
    scene = argv[i + 1] if i + 1 < len(argv) else ""
    if scene not in SCENES:
        sys.exit(f"--scene 은 {' | '.join(SCENES)} 중 하나")
    del argv[i:i + 2]
defaults = SCENES[scene] + [("--harvest", ["all"])]
for flag, value in defaults:
    if flag not in argv:
        argv += [flag, *value]
sys.argv = [str(DEMO), *argv]
runpy.run_path(str(DEMO), run_name="__main__")
