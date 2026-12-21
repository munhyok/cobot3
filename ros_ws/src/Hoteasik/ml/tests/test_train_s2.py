"""Task 5: S2 시작 모델이 포즈이고 S1(탐지) 가중치를 이어받는지."""
import _helpers
from _helpers import run_all

import torch
from ultralytics import YOLO

from strawberry_common import MODELS
from train import build_s2_model


def test_s2_model_is_pose_and_keeps_backbone():
    s1 = YOLO(str(MODELS / "yolov8s.pt"))  # E0 S1의 시작점과 같은 탐지 가중치
    m = build_s2_model("E0", MODELS / "yolov8s.pt")
    assert m.task == "pose"
    assert torch.equal(m.model.model[0].conv.weight.float(), s1.model.model[0].conv.weight.float())


def test_s2_model_from_yaml_is_unloaded():
    m = build_s2_model("E0", MODELS / "yolov8s_pose_strawberry.yaml")
    assert m.task == "pose"


if __name__ == "__main__":
    run_all(globals())
