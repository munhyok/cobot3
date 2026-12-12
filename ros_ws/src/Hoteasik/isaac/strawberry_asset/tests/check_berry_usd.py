"""딸기 USD 1개 작성 확인 (Isaac python: ./isaac_py.sh tests/check_berry_usd.py <임시폴더>)."""
import sys
from pathlib import Path

import numpy as np
from pxr import Sdf, Usd, UsdGeom, UsdShade

from berry_shape import make_body_mesh, sample_shape
from berry_texture import make_textures, save_textures
from usd_berry import write_berry_usd

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
rng = np.random.default_rng(0)
shape = sample_shape(rng)
mesh = make_body_mesh(shape)
tex = save_textures(make_textures(shape, 0.95, rng, size=128), out / "textures", "berry_t")
usd_path = out / "berry_t.usd"
write_berry_usd(usd_path, mesh, tex)

stage = Usd.Stage.Open(str(usd_path))
assert stage.GetDefaultPrim().GetPath() == Sdf.Path("/Berry"), stage.GetDefaultPrim()
assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
assert UsdGeom.GetStageMetersPerUnit(stage) == 1.0
body = UsdGeom.Mesh(stage.GetPrimAtPath("/Berry/Body"))
pts = body.GetPointsAttr().Get()
assert len(pts) == len(mesh.points)
st = UsdGeom.PrimvarsAPI(body).GetPrimvar("st")
assert st and len(st.Get()) == len(mesh.points)
mat, _ = UsdShade.MaterialBindingAPI(body.GetPrim()).ComputeBoundMaterial()
assert mat, "material not bound"
shader = UsdShade.Shader(stage.GetPrimAtPath(mat.GetPath().AppendChild("Shader")))
src = shader.GetPrim().GetAttribute("info:mdl:sourceAsset").Get()
assert src.path == "OmniPBR_ClearCoat.mdl", src
for name in ("diffuse_texture", "normalmap_texture", "clearcoat_normalmap_texture", "reflectionroughness_texture"):
    a = shader.GetInput(name).Get()
    assert a.path.startswith("./"), (name, a.path)
    assert (usd_path.parent / a.path).exists(), (name, a.path)
assert shader.GetInput("enable_clearcoat").Get() is True
print("OK")
