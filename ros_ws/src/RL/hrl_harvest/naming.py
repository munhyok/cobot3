"""실행 이름·체크포인트 경로. 형식: pc{1|2}_{option}_seed{n}, 기존 파일 덮어쓰기 금지."""
import re
import shutil
from pathlib import Path
from typing import Iterable

from hrl_harvest.config import Option

_OC_NAMES = ("oc_named", "oc_pure2", "oc_pure4")


def run_name(pc: int, option: "Option | str", seed: int) -> str:
    if pc not in (1, 2):
        raise ValueError(f"pc 는 1 또는 2 여야 합니다: {pc}")
    opt = option.value if isinstance(option, Option) else str(option)
    if opt not in {o.value for o in Option} and opt not in _OC_NAMES:
        raise ValueError(f"알 수 없는 옵션 이름: {opt}")
    return f"pc{pc}_{opt}_seed{int(seed)}"


def export_checkpoint(src: Path, shared_dir: Path, name: str) -> Path:
    dst = Path(shared_dir) / f"{name}.pt"
    Path(shared_dir).mkdir(parents=True, exist_ok=True)
    if dst.exists():
        raise FileExistsError(f"이미 존재하는 체크포인트: {dst}")
    shutil.copyfile(src, dst)
    return dst


def find_option_checkpoints(shared_dir: Path, options: Iterable[Option]) -> dict:
    found = {}
    for opt in options:
        pat = re.compile(rf"pc[12]_{re.escape(Option(opt).value)}_seed\d+\.pt")
        files = [p for p in Path(shared_dir).iterdir() if pat.fullmatch(p.name)]
        if files:
            found[opt] = max(files, key=lambda p: p.stat().st_mtime)
    return found
