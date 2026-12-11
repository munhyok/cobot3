"""train.py --balance: 클래스 균형 학습 (S2 전용, 근거 문서 3.5 4번·3.6).

1) 오버샘플링: unripe(소수 클래스)가 있는 train 이미지를 balance.yaml의 oversample 배로 넣는다.
   에폭 길이가 늘고, Mosaic이 고르는 나머지 3장도 같은 확률로 복제분에서 뽑힌다.
2) 강한 증강: 복제분(추가로 넣은 인덱스)에만 strong_aug 값(기하 증강)을 쓴 별도 파이프라인을 적용한다.
   Ultralytics는 Mosaic으로 4장을 합친 뒤 기하 변환을 하므로, 복제분 한 장을 고르면 그 Mosaic 전체가 강하게 변환된다.
   또 unripe 이미지 대부분(train 540장 중 473장)에 ripe도 있어 ripe도 함께 증강된다.
3) Focal Loss: 분류 손실의 BCE(v8DetectionLoss.bce)를 원소별 Focal(γ, α)로 바꾼다. TAL의 소프트 타깃에 그대로 적용.
   학습 모델에만 적용하며, 검증 손실(val/cls_loss)은 Ultralytics 기본 BCE로 계산된다(지표에는 영향 없음).

Ultralytics 소스(constraints.txt: 수정 금지)는 건드리지 않고 하위 클래스로만 바꾼다.
저장되는 best.pt에는 criterion이 빠지므로(trainer가 저장 전 None으로 지움) evaluate.py·export.py는 그대로 쓴다.
"""
from __future__ import annotations

from copy import copy

import torch
import torch.nn.functional as F
from torch import nn
from ultralytics.data.dataset import YOLODataset
from ultralytics.models.yolo.pose import PoseTrainer
from ultralytics.utils import LOGGER
from ultralytics.utils.torch_utils import unwrap_model

MINORITY = 1  # s2.yaml names: 0 ripe, 1 unripe


class FocalBCE(nn.Module):
    """원소별 Focal Loss (reduction 없음). Ultralytics FocalLoss와 같은 식(TF 구현)이고, 합산은 호출 쪽이 한다."""

    def __init__(self, gamma: float, alpha: float):
        super().__init__()
        self.gamma, self.alpha = gamma, alpha

    def forward(self, pred: torch.Tensor, label: torch.Tensor) -> torch.Tensor:
        loss = F.binary_cross_entropy_with_logits(pred, label, reduction="none")
        p = pred.sigmoid()
        p_t = label * p + (1 - label) * (1 - p)
        loss = loss * (1.0 - p_t) ** self.gamma
        if self.alpha > 0:
            loss = loss * (label * self.alpha + (1 - label) * (1 - self.alpha))
        return loss


class BalancedDataset(YOLODataset):
    """인덱스 [0, n_base)는 원본, [n_base, len)는 소수 클래스 이미지 복제분(강한 증강)."""

    def setup_balance(self, hyp, oversample: int, strong_aug: dict):
        self.n_base = len(self.labels)
        minority = [i for i, lb in enumerate(self.labels) if (lb["cls"] == MINORITY).any()]
        self.extra = minority * (oversample - 1)
        self.strong_aug = dict(strong_aug)
        self._build_strong(hyp)
        LOGGER.info(f"[balance] unripe 포함 이미지 {len(minority)}/{self.n_base}장 ×{oversample} → "
                    f"에폭당 {len(self)}장, 복제분 증강 {self.strong_aug}")

    def _build_strong(self, hyp):
        h = copy(hyp)
        for k, v in self.strong_aug.items():
            setattr(h, k, v)
        self.strong_transforms = self.build_transforms(hyp=h)

    def _base(self, index: int) -> int:
        return index if index < self.n_base else self.extra[index - self.n_base]

    def __len__(self) -> int:
        return self.n_base + len(self.extra)

    def get_image_and_label(self, index: int, full: bool = False):
        return super().get_image_and_label(self._base(index), full=full)

    def __getitem__(self, index: int):
        t = self.transforms if index < self.n_base else self.strong_transforms
        return t(self.get_image_and_label(index))

    def close_mosaic(self, hyp):
        super().close_mosaic(hyp)  # hyp의 mosaic·mixup 등을 0으로 바꾸고 기본 파이프라인 재구성
        self._build_strong(hyp)  # 복제분 파이프라인도 같은 시점에 mosaic 끔


class BalancedPoseTrainer(PoseTrainer):
    """train.py가 balance(balance.yaml 내용)를 클래스 속성으로 넣은 뒤 model.train(trainer=...)로 쓴다."""

    balance: dict = {}

    def build_dataset(self, img_path, mode="train", batch=None):
        ds = super().build_dataset(img_path, mode, batch)
        if mode == "train":
            if type(ds) is not YOLODataset:
                raise TypeError(f"--balance는 YOLODataset만 지원 (받은 것: {type(ds).__name__})")
            ds.__class__ = BalancedDataset
            ds.setup_balance(copy(self.args), int(self.balance["oversample"]), self.balance.get("strong_aug", {}))
        return ds

    def _setup_train(self):
        super()._setup_train()
        m = unwrap_model(self.model)
        if getattr(m, "criterion", None) is None:
            m.criterion = m.init_criterion()
        if not hasattr(m.criterion, "bce"):
            raise TypeError(f"{type(m.criterion).__name__}에 bce가 없어 Focal Loss를 넣을 수 없음")
        g, a = float(self.balance["focal_gamma"]), float(self.balance["focal_alpha"])
        m.criterion.bce = FocalBCE(g, a)
        LOGGER.info(f"[balance] 분류 손실 BCE → Focal (gamma={g}, alpha={a})")
