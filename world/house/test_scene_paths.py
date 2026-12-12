"""경로·이동형 USD 회귀 검증. python test_scene_paths.py (Isaac 앱 불필요)."""
from __future__ import annotations

import _paths  # noqa: F401  (world / machine / common 폴더를 import 경로에 추가)
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from scene_paths import (
    PROJECT_DIR, asset_location, export_portable_scene, load_scene_inputs,
    project_path, relative_asset_path,
)

HAS_PXR = importlib.util.find_spec("pxr") is not None


def child(command, cwd):
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    env.pop("PYTHONPATH", None)
    result = subprocess.run(command, cwd=cwd, env=env, text=True, capture_output=True)
    if result.returncode:
        raise AssertionError(f"Command failed ({result.returncode}): {command}\n{result.stdout}\n{result.stderr}")
    return result


class PathsTest(unittest.TestCase):
    def test_relative_paths_are_independent_of_working_directory(self):
        with tempfile.TemporaryDirectory() as directory, patch("os.getcwd", return_value=directory):
            self.assertEqual(project_path("out/한글 공백.usd"), PROJECT_DIR / "out/한글 공백.usd")
            self.assertEqual(project_path(Path(directory) / "absolute.usd"), Path(directory) / "absolute.usd")
            self.assertEqual(asset_location("https://assets.example/a.usd"), "https://assets.example/a.usd")
            self.assertEqual(relative_asset_path("omniverse://server/model.usd", "out/saved.usd"), "omniverse://server/model.usd")
            self.assertEqual(relative_asset_path("out/mir.usd", "out/deep/scene.usd"), "../mir.usd")

    def test_missing_and_invalid_gt_have_actionable_errors(self):
        with tempfile.TemporaryDirectory() as directory:
            house = Path(directory) / "house.usd"
            with self.assertRaisesRegex(FileNotFoundError, "prepare_scene.py"):
                load_scene_inputs(house)
            house.touch()
            with self.assertRaisesRegex(FileNotFoundError, "GT JSON"):
                load_scene_inputs(house)
            gt = house.with_name("house_gt.json")
            gt.write_text("{}")
            with self.assertRaisesRegex(ValueError, "GT 형식"):
                load_scene_inputs(house)
            gt.write_text(json.dumps({"house": [], "aisles": "invalid", "berries": []}))
            with self.assertRaisesRegex(ValueError, "GT 형식"):
                load_scene_inputs(house)
            gt.write_text(json.dumps({"house": {}, "aisles": [], "berries": []}))
            self.assertEqual(load_scene_inputs(house)[1], gt)

    def test_driver_preflight_precedes_isaac_import(self):
        with tempfile.TemporaryDirectory() as directory:
            env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
            env.pop("PYTHONPATH", None)
            for name in ("machine/formation/formation_drive.py", "machine/nova_carter/nova_carter_drive.py",
                         "common/isaac_harvest_demo.py"):
                option = "--usd" if name.endswith("isaac_harvest_demo.py") else "--house"
                result = subprocess.run([sys.executable, str(_paths.ROOT / name), option,
                                         str(Path(directory) / "missing.usd")], cwd=directory,
                                        env=env, text=True, capture_output=True)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn("prepare_scene.py", result.stderr)
                self.assertNotIn("ModuleNotFoundError", result.stderr)

    def test_xacro_is_loaded_from_active_python_without_injecting_ros_paths(self):
        from mir250_asset import generate_urdf
        original_path = list(sys.path)
        with patch.dict(sys.modules, {"xacro": None}):
            with self.assertRaisesRegex(RuntimeError, "현재 Python 환경"):
                generate_urdf()
        self.assertEqual(sys.path, original_path)


@unittest.skipUnless(HAS_PXR, "usd-core 또는 Isaac Sim Python 필요")
class PortableUsdTest(unittest.TestCase):
    def test_asset_arrays_textures_and_duplicate_names_survive_relocation(self):
        from pxr import Sdf, Usd, UsdGeom
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            source = base / "옛 폴더"; source.mkdir()
            runtime = Usd.Stage.CreateInMemory()
            world = UsdGeom.Xform.Define(runtime, "/World")
            runtime.SetDefaultPrim(world.GetPrim())
            for name, extent in (("first", 1.0), ("second", 2.0)):
                folder = source / name; folder.mkdir()
                texture = folder / "same.png"; texture.write_bytes(name.encode())
                layer = Usd.Stage.CreateNew(str(folder / "same.usda"))
                cube = UsdGeom.Cube.Define(layer, "/Model"); cube.CreateSizeAttr(extent)
                layer.SetDefaultPrim(cube.GetPrim())
                cube.GetPrim().CreateAttribute("test:textures", Sdf.ValueTypeNames.AssetArray).Set([
                    Sdf.AssetPath("same.png"), Sdf.AssetPath("https://assets.example/remote.png")])
                layer.GetRootLayer().Save()
                UsdGeom.Xform.Define(runtime, f"/World/{name}").GetPrim().GetReferences().AddReference(str(folder / "same.usda"))
            original = runtime.GetRootLayer().ExportToString()
            export_portable_scene(runtime, base / "bundle" / "saved.usda")
            self.assertEqual(runtime.GetRootLayer().ExportToString(), original)
            moved = base / "새로운 한글 위치"
            shutil.move(str(base / "bundle"), str(moved)); shutil.rmtree(source)
            code = '''from pathlib import Path
from pxr import Usd, UsdGeom, Sdf
import sys
p=Path(sys.argv[1]); stage=Usd.Stage.Open(str(p/'saved.usda'))
for name,size in [('first',1),('second',2)]:
 prim=stage.GetPrimAtPath('/World/'+name)
 assert UsdGeom.Cube(prim).GetSizeAttr().Get()==size
for f in p.rglob('*.usda'):
 layer=Sdf.Layer.FindOrOpen(str(f))
 assert all(not Path(a).is_absolute() for a in layer.GetExternalReferences())
 for prim in layer.rootPrims:
  if 'test:textures' in prim.attributes:
   values=prim.attributes['test:textures'].default
   assert (f.parent/values[0].path).read_bytes() in (b'first',b'second')
   assert values[1].path=='https://assets.example/remote.png'
'''
            child([sys.executable, "-c", code, str(moved)], base)

    def test_udim_tiles_are_copied_and_url_is_preserved(self):
        from pxr import Sdf, Usd, UsdGeom
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory); source = base / "source"; source.mkdir()
            for tile in (1001, 1002):
                (source / f"skin.{tile}.png").write_bytes(str(tile).encode())
            stage = Usd.Stage.CreateInMemory()
            prim = UsdGeom.Xform.Define(stage, "/World").GetPrim()
            prim.CreateAttribute("test:skin", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(source / "skin.<UDIM>.png")))
            manifest = export_portable_scene(stage, base / "bundle" / "saved.usda")
            shutil.rmtree(source)
            loaded = Usd.Stage.Open(str(base / "bundle" / "saved.usda"))
            asset = loaded.GetPrimAtPath("/World").GetAttribute("test:skin").Get().path
            for tile in (1001, 1002):
                self.assertTrue((base / "bundle" / asset.replace("<UDIM>", str(tile))).is_file())
            self.assertEqual(len(manifest["files"]), 3)

    def test_export_failure_does_not_publish_or_overwrite_original(self):
        from pxr import Sdf, Usd, UsdGeom
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory); output = base / "saved.usda"; output.write_text("existing output")
            stage = Usd.Stage.CreateInMemory()
            UsdGeom.Xform.Define(stage, "/World").GetPrim().CreateAttribute("test:missing", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(base / "missing.png")))
            original = stage.GetRootLayer().ExportToString()
            with self.assertRaises(FileNotFoundError):
                export_portable_scene(stage, output)
            self.assertEqual(output.read_text(), "existing output")
            self.assertEqual(stage.GetRootLayer().ExportToString(), original)
            self.assertFalse((base / "saved_assets").exists())

    def test_root_file_cannot_be_overwritten_by_export(self):
        from pxr import Usd, UsdGeom
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "original.usda"
            stage = Usd.Stage.CreateNew(str(source)); UsdGeom.Xform.Define(stage, "/World"); stage.GetRootLayer().Save()
            original = source.read_bytes()
            with self.assertRaises(ValueError):
                export_portable_scene(stage, source)
            self.assertEqual(source.read_bytes(), original)

    def test_real_project_and_robot_bundle_work_with_original_folder_deleted(self):
        with tempfile.TemporaryDirectory(prefix="strawberry-portability-") as directory:
            base = Path(directory); original = base / "원래 저장소"
            repo = original / "딸기 저장소"  # world/house + machine + common 을 구조 그대로 복사 (폴더 간 import 포함)
            for part in ("world/house", "machine", "common"):
                shutil.copytree(_paths.ROOT / part, repo / part,
                                ignore=shutil.ignore_patterns("out", ".venv", "venv", "__pycache__"))
            copied = repo / "world" / "house"
            cwd = base / "관계없는 실행 폴더"; cwd.mkdir()
            child([sys.executable, str(copied / "prepare_scene.py"), "--rows", "2", "--length", "0.4", "--with-mir"], cwd)
            house = copied / "out/strawberry_house.usd"
            gt_path = house.with_name("strawberry_house_gt.json")
            self.assertTrue(house.is_file()); self.assertTrue(gt_path.is_file())
            gt = json.loads(gt_path.read_text())
            self.assertFalse(Path(gt["usd"]).is_absolute())
            self.assertTrue(all(not Path(p).is_absolute() for p in gt["bed_files"]))
            save = original / "share" / "주행 장면.usda"
            code = '''from pathlib import Path
import json,sys
project=Path(sys.argv[1]); sys.path.insert(0,str(project)); import _paths
from pxr import Usd,UsdGeom
from scene_paths import DEFAULT_HOUSE,load_scene_inputs,export_portable_scene
from mir250_asset import DEFAULT_USD
from robot_a_conveyor import build_robot_a,RobotAConfig,Role,CrateState
house,gt_path,data=load_scene_inputs()
assert house==DEFAULT_HOUSE and data['berries']
stage=Usd.Stage.CreateInMemory();stage.GetRootLayer().subLayerPaths.append(str(house))
stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
build_robot_a(stage,'/World/Loader',(0,0,0),0,RobotAConfig(),Role.FRONT,CrateState.FULL,mir_usd=str(DEFAULT_USD))
# 예전 GT의 다른 PC 절대경로도 실제 복사된 베드에 대응시켜 재작성한다.
data['bed_files']=['/old/computer/'+p for p in data['bed_files']]
gt_path.write_text(json.dumps(data))
export_portable_scene(stage,sys.argv[2],gt_path)
'''
            child([sys.executable, "-c", code, str(copied), str(save)], cwd)
            moved_repo = base / "이동 후 저장소"
            moved_project = moved_repo / "world" / "house"
            moved_bundle = base / "이동 후 장면"
            shutil.move(str(repo), str(moved_repo)); shutil.move(str(save.parent), str(moved_bundle))
            shutil.rmtree(original)
            self.assertFalse(original.exists())
            code = '''from pathlib import Path
import json,sys
from pxr import Usd,Sdf,UsdPhysics
project=Path(sys.argv[1]); sys.path.insert(0,str(project)); import _paths
from shape_library import d4_profiles
from scene_paths import load_scene_inputs
assert len(d4_profiles())==199
house,_,data=load_scene_inputs()
house_stage=Usd.Stage.Open(str(house))
assert house.is_file() and house_stage.GetPrimAtPath('/World/Farm/Row_00').IsValid()
bundle=Path(sys.argv[2]); root=bundle/'주행 장면.usda'
stage=Usd.Stage.Open(str(root)); assert stage.GetPrimAtPath('/World/Loader/MiR/base_link').IsValid()
data=json.loads((bundle/'주행 장면_gt.json').read_text())
assert data['usd']==root.name and len(data['bed_files'])==2
for path in data['bed_files']:assert not Path(path).is_absolute() and (bundle/path).is_file()
for berry in data['berries']:
 body=stage.GetPrimAtPath(berry['fruit_prim'])
 assert body.IsValid() and UsdPhysics.MassAPI(body).GetMassAttr().Get()>0
for path in bundle.rglob('*'):
 if path.suffix in ('.usd','.usda','.usdc'):
  layer=Sdf.Layer.FindOrOpen(str(path))
  for asset in layer.GetExternalReferences():
   assert not Path(asset).is_absolute(),asset
   assert (path.parent/asset).is_file(),asset
print('Relocated code, 199 profiles, house payloads, MiR robot, GT and all fruit masses passed.')
'''
            child([sys.executable, "-c", code, str(moved_project), str(moved_bundle)], cwd)
            # 옮긴 코드로 새 씬을 다른 현재 작업 폴더에서 다시 생성한다.
            child([sys.executable, str(moved_project / "prepare_scene.py"), "--rows", "1", "--length", "0.2",
                   "--out", "out/또 다른 위치/새 딸기.usda"], cwd)
            self.assertTrue((moved_project / "out/또 다른 위치/새 딸기_gt.json").is_file())
            self.assertFalse((cwd / "out").exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)
