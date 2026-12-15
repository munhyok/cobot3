"""privacy_check 단위 테스트 (pytest 없이 `python tests/test_privacy_check.py`, ml .venv)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

from PIL import Image  # noqa: E402
from _helpers import run_all  # noqa: E402

from privacy_check import exif_flags, exclusion_reasons  # noqa: E402


def test_png_without_exif(tmp):
    p = tmp / "a.png"
    Image.new("RGB", (8, 8)).save(p)
    assert exif_flags(p) == {"has_exif": False, "has_gps": False}


def test_jpeg_with_gps(tmp):
    p = tmp / "b.jpg"
    img = Image.new("RGB", (8, 8))
    exif = Image.Exif()
    exif[0x010F] = "CameraMaker"
    exif[0x8825] = {1: "N", 2: (37.0, 30.0, 0.0)}  # GPSInfo
    img.save(p, exif=exif)
    f = exif_flags(p)
    assert f["has_exif"] and f["has_gps"]


def test_broken_file_does_not_crash(tmp):
    p = tmp / "c.jpg"
    p.write_bytes(b"not an image")
    assert exif_flags(p) == {"has_exif": False, "has_gps": False, "error": True}


def test_exclusion_reasons():
    assert exclusion_reasons({"has_exif": False, "has_gps": True}, n_person=0) == ["gps"]
    assert exclusion_reasons({"has_exif": True, "has_gps": False}, n_person=2) == ["person"]
    assert exclusion_reasons({"has_exif": True, "has_gps": False}, n_person=0) == []


if __name__ == "__main__":
    run_all(globals())
