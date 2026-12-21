"""Task 3: S1 5칸 / S2·교차 14칸, yaml의 kpt_shape·flip_idx."""
import _helpers
from _helpers import run_all

import yaml

import build_splits as bs
from strawberry_common import NAMES_1CLS, NAMES_2CLS, write_yolo

KPT_ROW = (0, 0.5, 0.5, 0.2, 0.3, 0.5, 0.1, 2, 0.5, 0.35, 1, 0.5, 0.65, 2)


def _setup(tmp):
    """임시 SRC(imanlab 14칸 1장, luke 5칸 1장)와 DATASETS로 바꾼다."""
    bs.SRC, bs.DATASETS = tmp / "src", tmp
    rows = []
    for ds, iid, lab in (("imanlab", "imanlab_00000", KPT_ROW), ("luke", "luke_00000", (1, 0.5, 0.5, 0.2, 0.3))):
        img = bs.SRC / ds / "images" / f"{iid}.jpg"
        img.parent.mkdir(parents=True)
        img.write_bytes(b"x")
        write_yolo(bs.SRC / ds / "labels" / f"{iid}.txt", [lab])
        rows.append({"dataset": ds, "id": iid, "split": "train", "orig": str(img)})
    return rows


def _line(tmp, name, iid):
    return (tmp / name / "labels" / "train" / f"{iid}.txt").read_text().strip()


def test_s1_stays_5_columns(tmp):
    rows = _setup(tmp)
    bs.build("s1", rows, NAMES_1CLS, to_single=True, kpt=False)
    assert _line(tmp, "s1", "imanlab_00000") == "0 0.500000 0.500000 0.200000 0.300000"
    assert _line(tmp, "s1", "luke_00000").split()[0] == "0"


def test_s2_pads_missing_kpts(tmp):
    rows = _setup(tmp)
    bs.build("s2", rows, NAMES_2CLS, to_single=False, kpt=True)
    luke = _line(tmp, "s2", "luke_00000").split()
    assert len(luke) == 14 and luke[0] == "1" and luke[5:] == ["0.000000", "0.000000", "0"] * 3
    iman = _line(tmp, "s2", "imanlab_00000").split()
    assert len(iman) == 14 and iman[7] == "2" and iman[10] == "1"


def test_pose_yaml_has_kpt_shape_and_flip_idx(tmp):
    rows = _setup(tmp)
    bs.build("s1", rows, NAMES_1CLS, to_single=True, kpt=False)
    bs.build("s2", rows, NAMES_2CLS, to_single=False, kpt=True)
    y = yaml.safe_load((tmp / "s2.yaml").read_text())
    assert y["kpt_shape"] == [3, 3] and y["flip_idx"] == [0, 1, 2]
    assert "kpt_shape" not in yaml.safe_load((tmp / "s1.yaml").read_text())


def test_kpt_subset_has_only_imanlab(tmp):
    rows = _setup(tmp)
    for r in rows:
        r["split"] = "test"
    bs.build("s2", rows, NAMES_2CLS, to_single=False, kpt=True)
    bs.build_kpt_subset("s2", rows, NAMES_2CLS)
    lines = (tmp / "s2_kpt_test.txt").read_text().split()
    assert len(lines) == 1 and "imanlab_00000" in lines[0] and "/images/test/" in lines[0]
    from ultralytics.data.utils import check_det_dataset

    d = check_det_dataset(str(tmp / "s2_kpt.yaml"))
    assert d["kpt_shape"] == [3, 3] and str(d["test"]).endswith("s2_kpt_test.txt")


def test_cross_yaml_accepted_by_ultralytics(tmp):
    rows = _setup(tmp)
    for r in rows:
        r["split"] = "test_cross"
    bs.build("test_cross", rows, NAMES_2CLS, to_single=False, kpt=True)
    from ultralytics.data.utils import check_det_dataset

    d = check_det_dataset(str(tmp / "test_cross.yaml"))  # train 키가 없으면 SyntaxError
    assert str(d["train"]).endswith("images/test")


if __name__ == "__main__":
    run_all(globals())
