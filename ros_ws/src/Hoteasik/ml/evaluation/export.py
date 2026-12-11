"""ONNX 내보내기와 배포 지표 (계획 6.7, 8장).

1) yolo export format=onnx imgsz=640 opset=17 simplify=True → best.onnx (best.pt 옆)
2) 추론 지연: ONNX Runtime GPU, 640×640, 배치 1, 워밍업 10회 후 100회 평균 (ms)
3) --data를 주면 PyTorch와 ONNX의 mAP@0.5:0.95 차이 (%p)

사용: python evaluation/export.py --weights runs/train/E2_S2_seed0/weights/best.pt [--data datasets/s2.yaml]
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np
from ultralytics import YOLO


def latency_ms(onnx_path: str, imgsz: int, runs: int = 100) -> tuple[float, str]:
    import onnxruntime as ort

    sess = ort.InferenceSession(onnx_path, providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
    inp = sess.get_inputs()[0].name
    x = np.random.rand(1, 3, imgsz, imgsz).astype(np.float32)
    for _ in range(10):
        sess.run(None, {inp: x})
    t = time.perf_counter()
    for _ in range(runs):
        sess.run(None, {inp: x})
    return (time.perf_counter() - t) / runs * 1000, sess.get_providers()[0]


def main(a):
    model = YOLO(a.weights)
    onnx_path = model.export(format="onnx", imgsz=a.imgsz, opset=17, simplify=True)
    ms, provider = latency_ms(onnx_path, a.imgsz)
    size_mb = Path(onnx_path).stat().st_size / 1e6
    print(f"\nONNX: {onnx_path} ({size_mb:.1f} MB)\n추론 지연: {ms:.2f} ms ({provider}, 목표 ≤ 30 ms)")
    if a.data:
        kw = dict(data=a.data, split=a.split, imgsz=a.imgsz, batch=1, device=a.device, plots=False, verbose=False)
        mp = YOLO(a.weights).val(**kw)
        mo = YOLO(onnx_path, task=model.task).val(**kw)  # 포즈 모델은 task="pose"로 열어야 키포인트를 읽는다
        pt, ox = mp.box.map, mo.box.map
        print(f"박스 mAP@0.5:0.95  PyTorch {pt:.4f} / ONNX {ox:.4f} / 차이 {abs(pt - ox) * 100:.2f} %p (목표 ≤ 0.5 %p)")
        if model.task == "pose":
            pt, ox = mp.pose.map, mo.pose.map
            print(f"포즈 mAP@0.5:0.95  PyTorch {pt:.4f} / ONNX {ox:.4f} / 차이 {abs(pt - ox) * 100:.2f} %p (목표 ≤ 0.5 %p)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--data", help="PyTorch↔ONNX mAP 비교용 데이터 yaml")
    ap.add_argument("--split", default="test")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--device", default="0")
    main(ap.parse_args())
