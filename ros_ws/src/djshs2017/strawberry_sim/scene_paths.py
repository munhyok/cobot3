"""코드 기준 경로, USD/GT 사전 검사, 이동 가능한 주행 씬 저장.

상대 CLI 경로는 이 모듈이 있는 폴더 기준이다. 계산 중에는 절대경로를
사용하되, 공유용 USD에는 묶음 내부의 상대경로와 외부 URL만 기록한다.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
from urllib.parse import unquote, urlsplit

PROJECT_DIR = Path(__file__).resolve().parent
DEFAULT_HOUSE = PROJECT_DIR / "out" / "strawberry_house.usd"
_URL = re.compile(r"^[A-Za-z][A-Za-z0-9+.-]*://")
_USD_SUFFIXES = {".usd", ".usda", ".usdc"}


def project_path(value: str | Path) -> Path:
    """명시한 절대경로는 유지하고, 상대경로는 코드 위치에 고정한다."""
    path = Path(value).expanduser()
    return (path if path.is_absolute() else PROJECT_DIR / path).resolve()


def asset_location(value: str | Path) -> str:
    """외부 URL은 변경하지 않고, 로컬 에셋은 코드 기준으로 찾는다."""
    value = str(value)
    return value if _URL.match(value) else str(project_path(value))


def relative_asset_path(value: str | Path, owner_file: str | Path) -> str:
    """파일 레이어에 바로 작성할 참조. URL은 보존한다."""
    value = str(value)
    if _URL.match(value):
        return value
    return Path(os.path.relpath(project_path(value), project_path(owner_file).parent)).as_posix()


def gt_file_for(house: str | Path) -> Path:
    house = project_path(house)
    return house.with_name(house.stem + "_gt.json")


def load_scene_inputs(house: str | Path = DEFAULT_HOUSE, gt: str | Path | None = None):
    """Isaac 앱을 켜기 전에 USD와 대응 GT를 검사한다. 누락 파일을 덮어쓰지 않는다."""
    house = project_path(house)
    gt_path = project_path(gt) if gt is not None else gt_file_for(house)
    hint = "prepare_scene.py로 USD·GT·베드 파일을 함께 생성하세요."
    if not house.is_file():
        raise FileNotFoundError(f"하우스 USD가 없습니다: {house}. {hint}")
    if not gt_path.is_file():
        raise FileNotFoundError(f"대응 GT JSON이 없습니다: {gt_path}. {hint}")
    with gt_path.open(encoding="utf-8") as stream:
        data = json.load(stream)
    if (not isinstance(data, dict) or not isinstance(data.get("house"), dict)
            or not isinstance(data.get("aisles"), list) or not isinstance(data.get("berries"), list)):
        raise ValueError(f"하우스 GT 형식이 아닙니다: {gt_path}. {hint}")
    return house, gt_path, data


def export_portable_scene(stage, output: str | Path, gt: str | Path | None = None) -> dict:
    """루트 레이어와 재귀적인 로컬 의존 파일을 복사해 상대참조로 저장한다.

    실행 중 stage/원본 에셋은 수정하지 않는다. URL은 그대로 유지한다.
    payload, reference, sublayer, texture AssetPath(배열 포함)를 처리한다.
    파일 형식 자체가 묶음인 USDZ는 그대로 복사한다.
    """
    from pxr import Sdf, UsdUtils

    output = project_path(output)
    if output.suffix.lower() not in _USD_SUFFIXES:
        raise ValueError("저장할 씬 확장자는 .usd, .usda, .usdc 중 하나여야 합니다")
    output.parent.mkdir(parents=True, exist_ok=True)
    source_root = stage.GetRootLayer()
    if source_root.realPath and Path(source_root.realPath).resolve() == output:
        raise ValueError("실행 중인 원본 USD와 다른 저장 경로를 지정하세요")
    gt_path = project_path(gt) if gt is not None else None
    gt_data = json.loads(gt_path.read_text(encoding="utf-8")) if gt_path else None
    assets_name = output.stem + "_assets"
    mapped = {}
    remote = set()

    # 전체 의존성 수집에 성공한 뒤 루트 파일을 마지막에 게시한다.
    with tempfile.TemporaryDirectory(prefix=".portable-scene-", dir=output.parent) as temporary:
        staging = Path(temporary)
        staged_output = staging / output.name

        def target_for(source):
            digest = hashlib.sha256(str(source).encode("utf-8")).hexdigest()[:16]
            return staging / assets_name / digest / source.name

        def copy_file(source):
            source = source.resolve()
            if source == output:
                raise ValueError(f"저장 경로가 입력 의존 파일과 같습니다: {source}")
            if source in mapped:
                return mapped[source]
            if not source.is_file():
                raise FileNotFoundError(f"씬의 로컬 의존 파일을 찾을 수 없습니다: {source}")
            destination = target_for(source)
            mapped[source] = destination  # 순환 reference/sublayer도 처리
            destination.parent.mkdir(parents=True, exist_ok=True)
            if source.suffix.lower() in _USD_SUFFIXES:
                original = Sdf.Layer.FindOrOpen(str(source))
                if not original:
                    raise ValueError(f"USD 레이어를 열 수 없습니다: {source}")
                duplicate = Sdf.Layer.CreateAnonymous(source.name)
                duplicate.TransferContent(original)
                UsdUtils.ModifyAssetPaths(duplicate, lambda asset: rewrite(asset, original, destination))
                if not duplicate.Export(str(destination)):
                    raise RuntimeError(f"USD 복사 실패: {source}")
            else:
                shutil.copy2(source, destination)
            return destination

        def rewrite(asset, owner, destination):
            if not asset:
                return asset  # 같은 레이어 내부 reference
            if _URL.match(asset) and not asset.lower().startswith("file://"):
                remote.add(asset)
                return asset
            if asset.lower().endswith(".mdl") and "/" not in asset and "\\" not in asset:
                # 폴더 없이 이름만 적힌 MDL (예: OmniPBR_ClearCoat.mdl) 은 Isaac Sim 이 자기 MDL 검색 경로에서 찾는
                # 내장 재질이다. 레이어 옆에 같은 이름의 파일이 실제로 있을 때만 복사한다.
                beside = Path(owner.realPath).parent / asset if owner.realPath else None
                if beside is None or not beside.is_file():
                    return asset
            if asset.startswith("anon:"):
                raise ValueError("파일로 저장되지 않은 anonymous 의존 레이어는 먼저 저장해야 합니다")
            # 패키지 내부 경로는 바깥 USDZ만 복사하고 선택 경로를 유지한다.
            outer, inner = asset, ""
            if ".usdz[" in asset.lower() and asset.endswith("]"):
                outer, bracket, remainder = asset.partition("[")
                inner = bracket + remainder
            if outer.lower().startswith("file://"):
                parsed = urlsplit(outer)
                if parsed.netloc not in ("", "localhost"):
                    raise ValueError(f"로컬 파일 URL의 호스트를 확인하세요: {outer}")
                source = Path(unquote(parsed.path))
            else:
                anchored = Sdf.ComputeAssetPathRelativeToLayer(owner, outer)
                source = Path(anchored)
                if not source.is_absolute():
                    base = Path(owner.realPath).parent if owner.realPath else PROJECT_DIR
                    source = base / source
            source = source.resolve()
            if "<UDIM>" in source.name:
                tiles = sorted(source.parent.glob(source.name.replace("<UDIM>", "[0-9][0-9][0-9][0-9]")))
                if not tiles:
                    raise FileNotFoundError(f"UDIM 타일이 없습니다: {source}")
                target = target_for(source)
                for tile in tiles:
                    destination_tile = target.parent / tile.name
                    destination_tile.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(tile, destination_tile)
                relative = os.path.relpath(target, destination.parent)
            else:
                relative = os.path.relpath(copy_file(source), destination.parent)
            return Path(relative).as_posix() + inner

        duplicate = Sdf.Layer.CreateAnonymous(output.name)
        duplicate.TransferContent(source_root)
        UsdUtils.ModifyAssetPaths(duplicate, lambda asset: rewrite(asset, source_root, staged_output))
        if not duplicate.Export(str(staged_output)):
            raise RuntimeError(f"씬 저장 실패: {output}")

        gt_name = None
        if gt_data is not None:
            gt_name = output.stem + "_gt.json"
            gt_data["usd"] = output.name
            beds = []
            for bed in gt_data.get("bed_files", []):
                candidate = Path(bed)
                candidate = (candidate if candidate.is_absolute() else gt_path.parent / candidate).resolve()
                if candidate not in mapped:
                    # 예전 GT의 절대경로가 오래되어도 실제 복사한 베드를 찾을 수 있다.
                    matches = [p for p in mapped if p.name == candidate.name and p.parent.name.endswith("_beds")]
                    if len(matches) != 1:
                        raise ValueError(f"GT의 베드 경로를 묶음에 대응시킬 수 없습니다: {bed}")
                    candidate = matches[0]
                beds.append(mapped[candidate].relative_to(staging).as_posix())
            gt_data["bed_files"] = beds
            (staging / gt_name).write_text(json.dumps(gt_data, ensure_ascii=False, indent=1), encoding="utf-8")
        manifest = {
            "usd": output.name,
            "gt": gt_name,
            "assets_directory": assets_name,
            "files": sorted(p.relative_to(staging).as_posix() for p in staging.rglob("*") if p.is_file()),
            "external_urls": sorted(remote),
            "note": "로컬 파일은 이 묶음에 포함됩니다. 외부 URL은 해당 서버에 접근할 수 있어야 합니다.",
        }
        manifest_name = output.stem + "_bundle.json"
        (staging / manifest_name).write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
        # 기존 묶음에 없는 파일을 임의로 지우지 않는다. 새 루트는 마지막에 교체한다.
        for source in sorted(staging.rglob("*")):
            if source.is_file() and source != staged_output:
                destination = output.parent / source.relative_to(staging)
                destination.parent.mkdir(parents=True, exist_ok=True)
                os.replace(source, destination)
        os.replace(staged_output, output)
    return manifest
