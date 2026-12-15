"""ripeness_v2 테스트 공통: 경로 + raises."""
import contextlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
for p in (HERE.parent, HERE.parents[1] / "ml" / "tests", HERE.parents[1] / "sim_adapt", HERE.parents[1] / "domain_gap",
          HERE.parents[1] / "ml", Path.home() / "strawberry_ml"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from _helpers import run_all, tmpdir  # noqa: E402,F401


@contextlib.contextmanager
def raises(exc, text: str):
    try:
        yield
    except exc as e:
        assert text in str(e), f"메시지에 '{text}' 없음: {e}"
        return
    raise AssertionError(f"{exc.__name__} 가 나지 않음")
