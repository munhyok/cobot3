"""make_berries.py 확인 (./isaac_py.sh tests/check_make_berries.py <임시폴더>)."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

SA = Path(__file__).resolve().parents[1]
out = Path(sys.argv[1])
runs = []
for k in range(2):
    d = out / f"run{k}"
    subprocess.run([sys.executable, str(SA / "make_berries.py"), "--out", str(d), "--count", "4",
                    "--tex-size", "256", "--seed", "7"], check=True)
    runs.append(json.loads((d / "berries.json").read_text()))
assert runs[0] == runs[1], "같은 seed 인데 berries.json 이 다름"
meta = runs[0]
d = out / "run0"
assert len(meta["berries"]) == 4
assert sum(b["ripe"] for b in meta["berries"]) == 3  # round(4*0.7)
for b in meta["berries"]:
    assert (d / b["file"]).exists()
    assert 0.030 - 1e-5 <= max(b["length"], 2 * b["mean_radius"]) <= 0.050 + 1e-5
    # max_radius = 실제 메시가 축에서 가장 멀리 나간 거리 (단면 찌그러짐 포함, 배치 충돌 검사용)
    stage = Usd.Stage.Open(str(d / b["file"]))
    body = stage.GetPrimAtPath("/Berry/Body")
    pts = np.asarray(UsdGeom.Mesh(body).GetPointsAttr().Get())
    assert abs(b["max_radius"] - np.linalg.norm(pts[:, :2], axis=1).max()) < 2e-5, b
    assert b["max_radius"] >= b["mean_radius"] > 0
    assert 100 <= b["n_achenes"] <= 250
    assert (0.85 <= b["ripeness"] <= 1.0) if b["ripe"] else (0.1 <= b["ripeness"] <= 0.6)
assert len(list((d / "textures").glob("*.png"))) == 12
# 모양 분류는 돌아가며 배정: 4개면 서로 다른 분류 4개
assert len({b["shape_class"] for b in meta["berries"]}) == 4
print("OK")
