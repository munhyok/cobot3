"""VG(vision-guided) 스케줄(VGPA 식 3)과 규칙 옵션 판정. 수치는 제안값."""
import math

from .config import Option

SKIP = "skip"


def vg_ratio(epoch, sr_ema, cfg=None, a_max=0.9, a_min=0.1, k=0.1, tau0=50, lam=2.0):
    """epoch 당 규칙(VG) 비율 [0.0, 1.0]."""
    if cfg is not None:
        a_max, a_min, k, tau0, lam = cfg.vg_a_max, cfg.vg_a_min, cfg.vg_k, cfg.vg_tau0, cfg.vg_lam
    ratio = a_max - (a_max - a_min) / (1.0 + math.exp(-k * (epoch - tau0)))
    return float(min(max(ratio * math.exp(-lam * sr_ema), 0.0), 1.0))


def vg_episode_count(epoch, sr_ema, m2, a_max=0.9, a_min=0.1, k=0.1, tau0=50, lam=2.0):
    """epoch 당 규칙(VG) 에피소드 수. [0, m2] 로 clamp 한 int."""
    n = math.floor(vg_ratio(epoch, sr_ema, None, a_max, a_min, k, tau0, lam) * m2)
    return int(min(max(n, 0), m2))


class SuccessEma:
    """상위 성공률 EMA. ema 는 0.0 에서 시작해 ema=(1-a)*ema + a*rate 로 갱신한다
    (첫 호출도 0 에서 섞이므로 초기에는 낮게 나온다)."""

    def __init__(self, alpha=0.1):
        self.alpha = alpha
        self.value = 0.0

    def update(self, rate):
        self.value = (1.0 - self.alpha) * self.value + self.alpha * float(rate)
        return self.value


def rule_option(kin_ok, grade, obs_stale):
    """검사 순서: 기구학 불가 -> SKIP, 관측 오래됨 -> OBSERVE, 가림 중·강 -> PUSH, 그 외 APPROACH."""
    out = []
    for k, g, s in zip(kin_ok.tolist(), grade.tolist(), obs_stale.tolist()):
        if not k:
            out.append(SKIP)
        elif s:
            out.append(Option.OBSERVE)
        elif g >= 2:
            out.append(Option.PUSH)
        else:
            out.append(Option.APPROACH)
    return out
