"""학습 파이프라인 점검 (실제 데이터 없이 몇 분). 계획 2.4, 5.1의 4번.

  1  환경: torch CUDA·sm_120, ultralytics 8.4.233 고정, tasks.py 패치, pip constraint
  2  third_party 소스: lsnet/model, HWD/HWD.py
  3  SKA: Triton(원본)과 순수 PyTorch(ska_torch)의 순전파·역전파 일치
  4  LSNet ImageNet 가중치 받기·불러오기
  5  E1·E2 포즈 모델 만들기 (yaml) + 640 입력 순전파 (GPU, CPU), 출력 4 + 2 + 키포인트 9
  6  ONNX: 무작위 가중치 E2 포즈를 내보내고 ONNX Runtime 출력이 PyTorch와 같은지
  7  키포인트가 있는 가짜 이미지 16장으로 train/train.py (E2 S2 포즈, 1 epoch) → evaluate.py → export.py

결과물: runs/check/<시각>/ (점검 후 지워도 됨). 실패해도 다음 단계로 넘어가고 끝에 요약을 출력한다.
사용: python evaluation/check.py [--skip 4,7]
"""
from __future__ import annotations

import csv
import argparse
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np
import torch

from strawberry_common import FLIP_IDX, KPT_SHAPE, MODELS, NKPT, ROOT, RUNS

PY = sys.executable
RESULTS: list[tuple[str, bool, str]] = []


def step(no: int, title: str):
    def deco(fn):
        def run(ctx):
            if str(no) in ctx["skip"]:
                RESULTS.append((f"{no}. {title}", None, "건너뜀"))
                return
            print(f"\n{'=' * 70}\n{no}. {title}\n{'=' * 70}")
            try:
                msg = fn(ctx) or ""
                RESULTS.append((f"{no}. {title}", True, msg))
                print(f"PASS {msg}")
            except Exception as e:
                traceback.print_exc()
                RESULTS.append((f"{no}. {title}", False, f"{type(e).__name__}: {e}"[:300]))
                print("FAIL")
        return run
    return deco


def no_pretrained_yaml(src: Path, dst: Path) -> Path:
    dst.write_text(src.read_text().replace("lsnet_t, True]]", "lsnet_t, False]]"))
    return dst


@step(1, "환경")
def check_env(ctx):
    import ultralytics

    assert torch.cuda.is_available(), "torch.cuda.is_available() = False"
    arch = torch.cuda.get_arch_list()
    assert "sm_120" in arch, f"sm_120 없음: {arch}"
    assert ultralytics.__version__ == "8.4.233", f"ultralytics {ultralytics.__version__} (8.4.233이어야 함, 패치 기준)"
    from ultralytics.nn import tasks

    assert hasattr(tasks, "LSNetBackbone") and hasattr(tasks, "HWD"), "tasks.py 패치 없음 (models/ultralytics_tasks_8.4.233.diff)"
    out = subprocess.run([PY, "-m", "pip", "config", "list"], capture_output=True, text=True).stdout
    assert "constraints.txt" in out, "pip constraint 설정 없음 (.venv/pip.conf)"
    return f"torch {torch.__version__}, {torch.cuda.get_device_name(0)}"


@step(2, "third_party 소스")
def check_sources(ctx):
    from strawberry_modules import HWD_FILE, LSNET_DIR, import_down_wt, import_lsnet

    missing = [str(p) for p in (LSNET_DIR / "lsnet.py", LSNET_DIR / "ska.py", HWD_FILE) if not p.exists()]
    assert not missing, f"없음: {missing}"
    import_lsnet()
    import_down_wt()
    return "lsnet, HWD import OK"


@step(3, "SKA Triton ↔ PyTorch 일치")
def check_ska(ctx):
    from strawberry_modules import import_lsnet, ska_torch

    import_lsnet()
    SKA = sys.modules["lsnet_model.ska"].SKA
    torch.manual_seed(0)
    x = torch.randn(2, 64, 40, 40, device="cuda", requires_grad=True)
    w = torch.randn(2, 8, 9, 40, 40, device="cuda", requires_grad=True)
    y1 = SKA()(x, w)
    g = torch.randn_like(y1)
    gx1, gw1 = torch.autograd.grad(y1, (x, w), g)
    y2 = ska_torch(x, w)
    gx2, gw2 = torch.autograd.grad(y2, (x, w), g)
    diffs = {k: (a - b).abs().max().item() for k, a, b in (("out", y1, y2), ("grad_x", gx1, gx2), ("grad_w", gw1, gw2))}
    assert all(v < 1e-3 for v in diffs.values()), f"차이 큼: {diffs}"
    return ", ".join(f"{k} {v:.1e}" for k, v in diffs.items())


@step(4, "LSNet ImageNet 가중치")
def check_pretrained(ctx):
    from strawberry_modules import LSNetBackbone

    m = LSNetBackbone("lsnet_t", pretrained=True)
    return f"파라미터 {sum(p.numel() for p in m.parameters()) / 1e6:.2f} M"


@step(5, "E1·E2 모델 생성 + 순전파")
def check_models(ctx):
    from ultralytics import YOLO

    msgs = []
    for exp, f in (("E1", "lsnet_pose_yolov8s.yaml"), ("E2", "lsnet_hwd_pose_yolov8s.yaml")):
        y = no_pretrained_yaml(MODELS / f, ctx["out"] / f)
        model = YOLO(str(y))
        # ultralytics 8.4.233의 info(verbose=False)는 None을 돌려주므로 직접 계산
        from ultralytics.utils.torch_utils import get_flops

        n_param = sum(p.numel() for p in model.model.parameters())
        gflops = get_flops(model.model, 640)
        net = model.model.eval()
        for dev in ("cuda", "cpu"):
            with torch.no_grad():
                out = net.to(dev)(torch.zeros(1, 3, 640, 640, device=dev))
            out = out[0] if isinstance(out, (list, tuple)) else out
            assert out.shape[1] == 4 + 2 + 3 * NKPT, f"{exp} 출력 모양 {tuple(out.shape)}"
        msgs.append(f"{exp} {n_param / 1e6:.2f} M, {gflops:.1f} GFLOPs")
    return "; ".join(msgs)


@step(6, "ONNX 내보내기 (무작위 가중치 E2)")
def check_onnx(ctx):
    import onnxruntime as ort
    from ultralytics import YOLO

    y = no_pretrained_yaml(MODELS / "lsnet_hwd_pose_yolov8s.yaml", ctx["out"] / "lsnet_hwd_pose_yolov8s.yaml")
    pt = ctx["out"] / "e2_random.pt"
    YOLO(str(y)).save(str(pt))
    onnx_path = YOLO(str(pt)).export(format="onnx", imgsz=640, opset=17, simplify=True)
    x = np.random.default_rng(0).random((1, 3, 640, 640), dtype=np.float32)
    net = YOLO(str(pt)).model.float().eval().cpu()
    with torch.no_grad():
        ref = net(torch.from_numpy(x))
    ref = (ref[0] if isinstance(ref, (list, tuple)) else ref).numpy()
    sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
    got = sess.run(None, {sess.get_inputs()[0].name: x})[0]
    diff = float(np.abs(ref - got).max())
    assert ref.shape == got.shape, f"모양 다름 {ref.shape} vs {got.shape}"
    assert diff < 1e-2 * max(1.0, float(np.abs(ref).max())), f"출력 차이 큼: {diff}"
    return f"{onnx_path}, 최대 차이 {diff:.1e}"


def make_fake_dataset(root: Path, n: int = 16):
    import cv2

    rng = np.random.default_rng(0)
    for split in ("train", "val"):
        for i in range(n if split == "train" else n // 2):
            img = (rng.random((480, 640, 3)) * 80 + 40).astype(np.uint8)
            rows = []
            for _ in range(rng.integers(1, 5)):
                c = int(rng.integers(0, 2))
                cx, cy, rx, ry = rng.uniform(60, 580), rng.uniform(60, 420), rng.uniform(12, 40), rng.uniform(15, 45)
                cv2.ellipse(img, (int(cx), int(cy)), (int(rx), int(ry)), 0, 0, 360, (30, 30, 220) if c == 0 else (40, 200, 60), -1)
                # 키포인트: 줄기 점 = 위 끝에서 0.5·ry 위, 꼭지 = 위 끝, 끝점 = 아래 끝 (보임 2)
                kps = [(cx, cy - 1.5 * ry), (cx, cy - ry), (cx, cy + ry)]
                kp = " ".join(f"{x / 640:.6f} {max(y, 0) / 480:.6f} 2" for x, y in kps)
                rows.append(f"{c} {cx / 640:.6f} {cy / 480:.6f} {2 * rx / 640:.6f} {2 * ry / 480:.6f} {kp}")
            (root / "images" / split).mkdir(parents=True, exist_ok=True)
            (root / "labels" / split).mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(root / "images" / split / f"{i:03d}.jpg"), img)
            (root / "labels" / split / f"{i:03d}.txt").write_text("\n".join(rows) + "\n")
    yml = root.parent / "fake.yaml"
    yml.write_text(f"path: {root}\ntrain: images/train\nval: images/val\ntest: images/val\n"
                   f"kpt_shape: {KPT_SHAPE}\nflip_idx: {FLIP_IDX}\nnames:\n  0: ripe\n  1: unripe\n")
    # Pose mAP용 (evaluate.py가 <이름>_kpt.yaml을 찾는다). 가짜 데이터는 전부 키포인트가 있어 같은 내용
    (root.parent / "fake_kpt.yaml").write_text(yml.read_text())
    return yml


@step(7, "가짜 데이터로 train → evaluate → export 스크립트")
def check_scripts(ctx):
    out = ctx["out"]
    data = make_fake_dataset(out / "fake")
    y = no_pretrained_yaml(MODELS / "lsnet_hwd_pose_yolov8s.yaml", out / "lsnet_hwd_pose_yolov8s.yaml")

    def run(args):
        print("$", " ".join(map(str, args)))
        subprocess.run([PY, *map(str, args)], check=True, cwd=ROOT)

    run(["train/train.py", "--exp", "E2", "--stage", "S2", "--weights", y, "--data", data, "--epochs", "1",
         "--batch", "4", "--workers", "0", "--project", out / "train", "--name", "E2_S2_seed0"])
    best = out / "train" / "E2_S2_seed0" / "weights" / "best.pt"
    assert best.exists(), "best.pt 없음"
    run(["evaluation/evaluate.py", "--weights", best, "--data", data, "--split", "val", "--metrics-dir", out / "metrics"])
    assert (out / "metrics" / "results.csv").exists(), "results.csv 없음"
    with open(out / "metrics" / "results.csv", newline="") as f:
        row = next(csv.DictReader(f))
    assert "pck01_calyx" in row, "results.csv에 키포인트 열 없음"
    assert row["pose_mAP50"] not in ("", "nan"), "Pose mAP가 fake_kpt.yaml로 계산되지 않음"
    run(["evaluation/export.py", "--weights", best, "--data", data, "--split", "val"])
    return f"결과 {out}"


def main(a):
    out = RUNS / "check" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    ctx = {"out": out, "skip": set(a.skip.split(",")) if a.skip else set()}
    for fn in (check_env, check_sources, check_ska, check_pretrained, check_models, check_onnx, check_scripts):
        fn(ctx)
    print(f"\n{'=' * 70}\n요약 (결과물: {out})")
    for title, ok, msg in RESULTS:
        print(f"  {'PASS' if ok else '건너뜀' if ok is None else 'FAIL'}  {title}  {msg}")
    sys.exit(0 if all(ok is not False for _, ok, _ in RESULTS) else 1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--skip", help="건너뛸 단계 번호, 예: 4,7")
    main(ap.parse_args())
