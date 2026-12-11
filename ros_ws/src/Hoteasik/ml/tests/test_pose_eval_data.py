"""Pose mAP용 데이터 yaml 찾기 (imanlab만, 설계 5.4)."""
import _helpers
from _helpers import run_all

from evaluate import pose_eval_data


def test_finds_kpt_yaml(tmp):
    (tmp / "s2.yaml").write_text("x")
    (tmp / "s2_kpt.yaml").write_text("x")
    assert pose_eval_data(tmp / "s2.yaml") == tmp / "s2_kpt.yaml"


def test_none_without_kpt_yaml(tmp):
    (tmp / "test_cross.yaml").write_text("x")
    assert pose_eval_data(tmp / "test_cross.yaml") is None


if __name__ == "__main__":
    run_all(globals())
