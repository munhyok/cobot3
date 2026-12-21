"""Task 1: 라벨 입출력 키포인트 칸."""
import _helpers  # noqa: F401  (경로 설정)
from _helpers import approx, run_all

from strawberry_common import FLIP_IDX, KPT_NAMES, KPT_SHAPE, NKPT, read_yolo, write_yolo


def test_constants():
    assert NKPT == 3 and KPT_NAMES == ("stem", "calyx", "tip") and KPT_SHAPE == [3, 3] and FLIP_IDX == [0, 1, 2]


def test_read_default_truncates_to_5(tmp):
    p = tmp / "a.txt"
    p.write_text("1 0.5 0.5 0.2 0.3 0.4 0.1 2 0.5 0.2 1 0.5 0.8 2\n")
    assert read_yolo(p) == [(1, 0.5, 0.5, 0.2, 0.3)]


def test_read_with_kpt_pads_zeros(tmp):
    p = tmp / "b.txt"
    p.write_text("0 0.5 0.5 0.2 0.3\n")
    assert read_yolo(p, with_kpt=True) == [(0, 0.5, 0.5, 0.2, 0.3) + (0.0,) * 9]


def test_roundtrip_with_kpt(tmp):
    row = (0, 0.5, 0.5, 0.2, 0.3, 0.4, 0.1, 2, 0.5, 0.2, 1, 0.0, 0.0, 0)
    write_yolo(tmp / "c.txt", [row])
    parts = (tmp / "c.txt").read_text().split()
    assert parts[0] == "0" and parts[7] == "2" and parts[10] == "1" and parts[13] == "0"  # 클래스·보임은 정수
    assert approx(read_yolo(tmp / "c.txt", with_kpt=True)[0], row)


def test_write_5_columns_unchanged(tmp):
    write_yolo(tmp / "d.txt", [(1, 0.5, 0.25, 0.1, 0.2)])
    assert (tmp / "d.txt").read_text() == "1 0.500000 0.250000 0.100000 0.200000\n"


if __name__ == "__main__":
    run_all(globals())
