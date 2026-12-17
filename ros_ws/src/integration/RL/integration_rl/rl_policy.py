"""numpy 만으로 .npz 정책을 돌린다 (ROS 노드용, torch 불필요).

출처: ~/shared/strawberry_hrl/RL/hrl_harvest/npz_policy.py 를 그대로 복사 (형식: RL/V4_NPZ_FORMAT.md).
다른 PC 에서도 재현되도록 패키지 안에 둔다. 원본을 고치면 이 파일도 같이 고칠 것.
"""
from __future__ import annotations

import json

import numpy as np


def _elu(x):
    return np.where(x > 0.0, x, np.expm1(np.minimum(x, 0.0)))


class NpzPolicy:
    def __init__(self, path):
        z = np.load(str(path), allow_pickle=False)
        self.meta = json.loads(str(z["meta_json"]))
        self.kind = self.meta["kind"]                 # "oc" | "single"
        self.num_options = int(self.meta["num_options"])
        self._w = {k: z[k].astype(np.float32) for k in z.files if k != "meta_json"}

    def _mlp(self, prefix, x):
        n = int(self.meta["layers"][prefix])
        h = np.asarray(x, dtype=np.float32)
        for i in range(n):
            h = h @ self._w[f"{prefix}.{i}.weight"].T + self._w[f"{prefix}.{i}.bias"]
            if i < n - 1:
                h = _elu(h)
        return h

    # ---- 하위 정책 ----
    def action(self, obs, option: int = 0):
        """평균 행동 (Δx,Δy,Δz,Δyaw,trigger), [-1,1] 로 자르기 전 값. obs [40] 또는 [N,40]."""
        prefix = "actor" if self.kind == "single" else f"option{int(option)}"
        return self._mlp(prefix, obs)

    # ---- 상위 정책 (OC 만) ----
    def option_logits(self, obs):
        self._need_oc()
        return self._mlp("pi", obs)

    def beta(self, obs):
        self._need_oc()
        return 1.0 / (1.0 + np.exp(-self._mlp("beta", obs)))

    def choose_option(self, obs) -> int:
        """결정론적 옵션 선택 (argmax π_Ω). obs [40]."""
        return int(np.argmax(self.option_logits(obs)))

    def _need_oc(self):
        if self.kind != "oc":
            raise RuntimeError("단일 정책 npz 에는 상위 head 가 없습니다")
