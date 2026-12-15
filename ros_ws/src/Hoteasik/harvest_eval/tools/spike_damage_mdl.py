"""멍 재질 확인 실험 (버리는 코드): berry_damage.mdl 이 RTX 에서 primvar 를 정점별로 읽는지 본다.

열매 4개를 나란히 놓는다 (카메라 기준 왼쪽 → 오른쪽):
  A. 원래 재질                         → 기준
  B. BerryDamage + vertex primvar      → 기대: x<0 반쪽만 갈색, 경계 부드러움   (이게 되면 paint_mode='mdl')
  C. BerryDamage + constant primvar=1  → 기대: 전체 갈색  (B 실패·C 성공이면 vertex 보간 문제)
  D. BerryDamage + damage_override=1   → 기대: 전체 갈색  (primvar 조회 자체가 안 되면 이것만 갈색 → paint_mode='whole')

실행 (ROS 미source 터미널):
  ~/isaacsim/python.sh ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/tools/spike_damage_mdl.py \
      2>&1 | tee ~/Desktop/cobot3/logs/spike_damage_mdl.log
창에서 확인 후 닫는다. --screenshot 을 주면 logs/spike_damage_mdl.png 도 저장한다.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
PKG = HERE.parents[1]
REPO = HERE.parents[5]
sys.path.insert(0, str(PKG))

p = argparse.ArgumentParser()
p.add_argument('--berry', default=str(REPO / 'world' / 'strawberries' / 'berry_000.usd'))
p.add_argument('--screenshot', action='store_true')
p.add_argument('--headless', action='store_true')
args = p.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': args.headless})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux  # noqa: E402

import damage_material as dm  # noqa: E402

print(f'[spike] MDL: {dm.MDL_PATH} (exists={dm.MDL_PATH.exists()})')
ctx = omni.usd.get_context()
ctx.new_stage()
for _ in range(10):
    app.update()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(1500.0)
UsdLux.DistantLight.Define(stage, '/World/Sun').CreateIntensityAttr(2000.0)

names = ['A_original', 'B_vertex', 'C_constant', 'D_override']
spacing = 0.06
bodies = {}
for i, n in enumerate(names):
    root = UsdGeom.Xform.Define(stage, f'/World/{n}')
    root.AddTranslateOp().Set(Gf.Vec3d((i - 1.5) * spacing, 0.0, 0.0))
    root.GetPrim().GetReferences().AddReference(args.berry)
for _ in range(5):
    app.update()

for n in names:
    body = None
    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith(f'/World/{n}/') and prim.GetName() == 'Body':
            body = prim
            break
    if body is None:
        raise SystemExit(f'[spike] Body 메시를 못 찾음: /World/{n}')
    bodies[n] = body

src = dm.source_shader(bodies['A_original'])
print(f'[spike] 원래 셰이더: {src.GetPath() if src else None}')
for n in names[1:]:
    mat = dm.create_damage_material(stage, f'/World/Looks/{n}', src)
    dm.bind(bodies[n], mat)
    if n == 'B_vertex':
        pts = dm.mesh_points(bodies[n])
        cx = float(np.median(pts[:, 0]))
        # x 중앙 기준 ±4 mm 에서 부드럽게 0→1
        vals = np.clip((cx - pts[:, 0]) / 0.008 + 0.5, 0.0, 1.0)
        dm.write_vertex_damage(bodies[n], vals)
        print(f'[spike] B: 정점 {len(pts)}개, damage>0.5 = {int((vals > 0.5).sum())}개')
    elif n == 'C_constant':
        dm.write_constant_damage(bodies[n], 1.0)
    else:
        dm.set_override(mat, 1.0)

set_camera_view(eye=[0.0, -0.28, 0.06], target=[0.0, 0.0, 0.0], camera_prim_path='/OmniverseKit_Persp')
print('[spike] 왼쪽부터 A 원래 | B vertex 반쪽 | C constant 전체 | D override 전체. 창을 닫으면 끝.')

for _ in range(120):
    app.update()
if args.screenshot:
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    out = REPO / 'logs' / 'spike_damage_mdl.png'
    capture_viewport_to_file(get_active_viewport(), str(out))
    for _ in range(30):
        app.update()
    print(f'[spike] 스크린샷: {out}')
while app.is_running() and not args.headless:
    app.update()
app.close()
