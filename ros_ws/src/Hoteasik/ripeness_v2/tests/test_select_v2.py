"""select_v2 단위 테스트 (ml .venv, 모델 없이)."""
import math

from _common import run_all

import select_v2 as sl

BOX = [100, 100, 160, 180]


def _per(gt, pred):
    return {"a": {"W": 640, "H": 480, "gt": gt, "pred": pred}}


def test_mode_rates_domestic_vs_export():
    per = _per([[2, *BOX]], [[2, 0.9, *BOX]])  # c70: 수출만 대상
    assert sl.mode_rates(per, "export")["miss_rate"] == 0.0
    assert math.isnan(sl.mode_rates(per, "domestic")["miss_rate"])
    per = _per([[1, *BOX]], [[3, 0.9, *BOX]])  # c80 를 c60 으로: 두 모드 모두 놓침
    assert sl.mode_rates(per, "export")["miss_rate"] == 1.0 and sl.mode_rates(per, "domestic")["miss_rate"] == 1.0
    per = _per([[2, *BOX]], [[1, 0.9, *BOX]])  # c70 을 c80 으로: 내수 오절단
    assert sl.mode_rates(per, "domestic")["false_harvest_rate"] == 1.0


def test_v1_mapping():
    per = _per([[1, *BOX]], [[0, 0.9, *BOX]])
    assert sl.mode_rates(per, "domestic", pred_map={0: 0, 1: 1})["miss_rate"] == 0.0
    per = _per([[3, *BOX]], [[0, 0.9, *BOX]])
    assert sl.mode_rates(per, "export", pred_map={0: 0, 1: 1})["false_harvest_rate"] == 1.0


def test_stage_confusion():
    per = _per([[0, *BOX], [6, 300, 300, 340, 360]], [[2, 0.9, *BOX], [5, 0.9, 500, 10, 540, 60]])
    cm = sl.stage_confusion(per)
    assert cm.shape == (8, 8) and cm[0, 2] == 1 and cm[6, 7] == 1 and cm[7, 5] == 1 and cm.sum() == 3


def test_rank_v2_worst_case():
    mk = lambda m, f: {k: {"miss_rate": m, "false_harvest_rate": f} for k in ("domestic", "export")}
    r = [{"name": "X", "real": mk(0.1, 0.1), "sim": mk(0.5, 0.1), "pose": {"real": 0.8, "sim": 0.8}},
         {"name": "Y", "real": mk(0.3, 0.1), "sim": mk(0.3, 0.1), "pose": {"real": 0.7, "sim": 0.7}}]
    assert [x["name"] for x in sl.rank_v2(r)] == ["Y", "X"]


def test_collect_with_v2_class_gt():
    # compare.per_image 는 v1 3×3 매칭을 안에서 돌려 정답 클래스 2 · 3 에서 IndexError → v2 는 정답 · 예측만 모은다
    import numpy as np
    from pathlib import Path
    from _common import tmpdir
    import cv2
    d = tmpdir()
    (d / "images" / "test").mkdir(parents=True); (d / "labels" / "test").mkdir(parents=True)
    cv2.imwrite(str(d / "images/test/a.png"), np.zeros((480, 640, 3), np.uint8))
    (d / "labels/test/a.txt").write_text("6 0.5 0.5 0.1 0.2 0 0 0 0 0 0 0 0 0\n2 0.2 0.2 0.1 0.1 0 0 0 0 0 0 0 0 0\n")

    class _T:
        def __init__(self, x): self.x = np.array(x, float)
        def cpu(self): return self
        def numpy(self): return self.x

    class _R:
        class boxes:
            xyxy = _T([[288, 192, 352, 288]]); cls = _T([6]); conf = _T([0.9])

    class _M:
        def predict(self, paths, **k): return [_R() for _ in paths]

    per = sl.collect(_M(), sorted((d / "images/test").glob("*.png")), batch=4, imgsz=640, device="cpu")
    v = per["a"]
    assert [g[0] for g in v["gt"]] == [6, 2] and v["pred"][0][:2] == [6, 0.9]
    assert abs(v["gt"][0][1] - 288) < 1e-6 and sl.stage_confusion(per)[6, 6] == 1


def test_collect_candidates(tmp):
    from pathlib import Path
    for n in ("v2_R_seed0", "v2_B_seed0", "old"):
        (tmp / n / "weights").mkdir(parents=True)
        (tmp / n / "weights" / "best.pt").write_text("")
    got = sl.collect_candidates(["B=/x/b.pt"], "v2_*", tmp)
    assert [n for n, _ in got] == ["B", "v2_B_seed0", "v2_R_seed0"]
    got = sl.collect_candidates(["v2_R_seed0=/x/r.pt"], "v2_*", tmp)
    assert dict(got)["v2_R_seed0"] == Path("/x/r.pt") and len(got) == 2
    assert sl.collect_candidates([], "zzz*", tmp) == []
    assert sl.collect_candidates([], None, tmp) == []


def test_run_dir_of(tmp):
    (tmp / "r" / "weights").mkdir(parents=True)
    (tmp / "r" / "results.csv").write_text("")
    assert sl.run_dir_of(tmp / "r" / "weights" / "best.pt") == tmp / "r"
    assert sl.run_dir_of(tmp / "x.pt") is None


def test_unknown_model_skipped():
    from pathlib import Path
    item = sl.classify("X", Path("/x.pt"), {0: "apple"})
    assert item == {"name": "X", "weights": "/x.pt", "reason": "알 수 없는 클래스 이름: ['apple']"}
    assert sl.classify("A", Path("/a.pt"), {0: "ripe", 1: "unripe"}) == "v1"


def _res(name, kind, miss):
    m = {"miss_rate": miss, "false_harvest_rate": 0.01}
    r = {"name": name, "kind": kind, "weights": f"/{name}.pt", "run_dir": None,
         "real": {"domestic": m, "export": m}, "sim": {"domestic": m, "export": m}, "pose": {}, "confusion": {}}
    if kind == "v2":
        r["pose"] = {"real": 0.9, "sim": 0.8}
    return r


def test_report_references_and_skipped():
    ranked = sl.rank_v2([_res("B", "v2", 0.2), _res("C1", "v2", 0.1)])
    txt = sl.report(ranked, [_res("A", "v1", 0.3), _res("v1", "v1", 0.4)],
                    [{"name": "X", "weights": "/x.pt", "reason": "알 수 없는 클래스 이름: ['apple']"}])
    assert ranked[0]["name"] == "C1"
    assert txt.count("| 참고 |") == 2 and "건너뜀" in txt and "X" in txt


def test_one_bad_model_does_not_stop_run(tmp):
    from pathlib import Path
    good, bad, det, missing = (tmp / f"{n}.pt" for n in ("good", "bad", "det", "missing"))
    for w in (good, bad, det):
        w.write_text("")

    class M:
        def __init__(self, names):
            self.names = names

    def load(w):
        if Path(w) == bad:
            raise RuntimeError("깨진 파일")
        return M({i: n for i, n in enumerate(sl.CLASS_NAMES)})

    def ev(w, tests, a, kind, model):
        if w == det:
            raise AttributeError("'DetMetrics' object has no attribute 'pose'")
        return {"weights": str(w), "kind": kind}

    cands = [("G", good), ("X", bad), ("D", det), ("M", missing)]
    ranked, refs, skipped = sl.run_candidates(cands, {}, None, load=load, evaluate=ev)
    assert [r["name"] for r in ranked] == ["G"] and refs == []
    assert [k["name"] for k in skipped] == ["X", "D", "M"]
    assert "깨진 파일" in skipped[0]["reason"] and "pose" in skipped[1]["reason"] and skipped[2]["reason"] == "파일 없음"

if __name__ == "__main__":
    run_all(globals())
