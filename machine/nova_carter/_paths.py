"""폴더 간 import 용 경로 설정. `import _paths` 한 줄이면 world / machine / common 의 코드 폴더가 sys.path 에 들어간다.

같은 내용의 파일이 각 코드 폴더에 하나씩 있다 (어느 폴더에서 실행해도 찾을 수 있게). 고칠 때는 전부 같이 고친다.
저장소 루트는 폴더 깊이가 아니라 'world/house 와 machine 이 함께 있는 폴더'로 찾으므로, 통째로 복사해도 동작한다.
"""
import sys
from pathlib import Path

CODE_DIRS = ("world/house", "machine/common", "machine/mir250", "machine/nova_carter", "machine/formation", "common")


def _find_root() -> Path:
    for p in Path(__file__).resolve().parents:
        if (p / "world" / "house").is_dir() and (p / "machine").is_dir():
            return p
    raise RuntimeError("저장소 루트를 찾지 못했습니다 (world/house 와 machine 폴더가 있어야 합니다)")


ROOT = _find_root()
for _d in CODE_DIRS:
    _p = str(ROOT / _d)
    if _p not in sys.path:
        sys.path.append(_p)
