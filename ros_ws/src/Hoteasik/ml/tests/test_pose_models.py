"""Task 4: 포즈 yaml 3개가 s 크기 포즈 모델로 만들어지고 출력이 4 + 2 + 9 채널인지."""
import _helpers
from _helpers import run_all, tmpdir

import torch
from ultralytics import YOLO

from strawberry_common import MODELS


def no_pretrained(src):
    """LSNet ImageNet 가중치를 받지 않는 사본 (check.py의 no_pretrained_yaml과 같은 방식, 파일 이름 유지)."""
    dst = tmpdir() / src.name
    dst.write_text(src.read_text().replace("lsnet_t, True]]", "lsnet_t, False]]"))
    return dst


def test_pose_models_build_and_forward():
    for f in ("yolov8s_pose_strawberry.yaml", "lsnet_pose_yolov8s.yaml", "lsnet_hwd_pose_yolov8s.yaml"):
        m = YOLO(str(no_pretrained(MODELS / f)))
        assert m.task == "pose", (f, m.task)
        with torch.no_grad():
            out = m.model.eval()(torch.zeros(1, 3, 640, 640))
        out = out[0] if isinstance(out, (list, tuple)) else out
        assert out.shape[1] == 4 + 2 + 9, (f, tuple(out.shape))
        n = sum(p.numel() for p in m.model.parameters())
        assert n < 15e6, (f, n)  # s 크기 (l로 만들어지면 40 M 이상)
        print(f"  {f}: {n / 1e6:.2f} M")


if __name__ == "__main__":
    run_all(globals())
