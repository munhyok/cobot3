"""테스트 공통: 경로 설정, 임시 폴더, 근사 비교, 실행기 (pytest 없이 `python tests/test_x.py`)."""
from __future__ import annotations

import os
import sys
import tempfile
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RAW = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser() / "raw"  # strawberry_common.RAW와 같음
for p in (ROOT, ROOT / "data", ROOT / "evaluation", ROOT / "train", ROOT / "models"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))


def tmpdir() -> Path:
    return Path(tempfile.mkdtemp(prefix="sbtest_"))


def approx(a, b, tol: float = 1e-6) -> bool:
    a, b = list(a), list(b)
    return len(a) == len(b) and all(abs(float(x) - float(y)) < tol for x, y in zip(a, b))


def run_all(ns: dict) -> None:
    """ns 안의 test_* 함수를 차례로 실행. 인자 tmp가 있으면 새 임시 폴더를 넘긴다."""
    import inspect

    failed = 0
    for name, fn in list(ns.items()):
        if not (name.startswith("test_") and callable(fn)):
            continue
        try:
            fn(tmpdir()) if "tmp" in inspect.signature(fn).parameters else fn()
            print(f"PASS {name}")
        except Exception:
            failed += 1
            print(f"FAIL {name}")
            traceback.print_exc()
    if failed:
        raise SystemExit(f"{failed}개 실패")
