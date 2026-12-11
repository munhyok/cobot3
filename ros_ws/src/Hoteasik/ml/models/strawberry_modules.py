"""LSNet 백본 래퍼와 HWD 다운샘플 모듈 (계획 5.1).

ultralytics/nn/tasks.py 패치가 이 파일을 import한다 (models/ultralytics_tasks_8.4.233.diff).
소스는 third_party/에 clone한 공식 코드를 그대로 쓴다:
  third_party/lsnet/model/   (THU-MIG/lsnet)
  third_party/HWD/HWD.py     (apple1986/HWD, Down_wt)

주의
- LSNet의 SKA는 Triton 커널이라 CPU와 ONNX 내보내기에서 동작하지 않는다.
  같은 계산을 하는 순수 PyTorch 구현(ska_torch)으로 자동 전환한다 (SKAAuto).
- LSNet 마지막 단계(blocks4)의 Attention은 위치 편향이 224 입력 해상도에 고정되어 있어
  640 입력에서 깨진다. 그래서 patch_embed+blocks1(/8), blocks2(/16), blocks3(/32)만 쓴다.
"""
from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F

THIRD_PARTY = Path(__file__).resolve().parents[1] / "third_party"
LSNET_DIR = THIRD_PARTY / "lsnet" / "model"
HWD_FILE = THIRD_PARTY / "HWD" / "HWD.py"

# lsnet/model/lsnet.py의 @register_model 함수와 같은 설정
LSNET_CFGS = {
    "lsnet_t": dict(embed_dim=[64, 128, 256, 384], depth=[0, 2, 8, 10], num_heads=[3, 3, 3, 4]),
    "lsnet_s": dict(embed_dim=[96, 192, 320, 448], depth=[1, 2, 8, 10], num_heads=[3, 3, 3, 4]),
    "lsnet_b": dict(embed_dim=[128, 256, 384, 512], depth=[4, 6, 8, 10], num_heads=[3, 3, 3, 4]),
}


# ----------------------------------------------------------------------------- 공식 코드 불러오기
def _load_package(name: str, init_file: Path):
    """폴더를 고유한 이름의 패키지로 등록한다 (체크포인트 unpickle 때 같은 이름으로 찾음)."""
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, init_file, submodule_search_locations=[str(init_file.parent)])
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def import_lsnet():
    """third_party/lsnet/model을 'lsnet_model' 패키지로 불러와 lsnet 모듈을 돌려준다."""
    if not (LSNET_DIR / "lsnet.py").exists():
        raise FileNotFoundError(f"LSNet 소스가 없음: {LSNET_DIR} (third_party에 clone 필요)")
    _load_package("lsnet_model", LSNET_DIR / "__init__.py")
    name = "lsnet_model.lsnet"
    if name in sys.modules:
        return sys.modules[name]
    # 공식 lsnet.py는 옛 timm 방식 _cfg(hf_hub=...)로 등록하는데, timm 1.0.x의 PretrainedCfg는
    # hf_hub를 받지 않는다(hf_hub_id로 바뀜). 원본 파일은 그대로 두고 불러올 때만 이름을 바꾼다.
    src_file = LSNET_DIR / "lsnet.py"
    src = src_file.read_text().replace("_cfg(hf_hub=", "_cfg(hf_hub_id=")
    spec = importlib.util.spec_from_loader(name, loader=None, origin=str(src_file))
    mod = importlib.util.module_from_spec(spec)
    mod.__file__ = str(src_file)
    mod.__package__ = "lsnet_model"
    sys.modules[name] = mod
    try:
        exec(compile(src, str(src_file), "exec"), mod.__dict__)
    except BaseException:
        del sys.modules[name]
        raise
    return mod


def import_down_wt():
    if not HWD_FILE.exists():
        raise FileNotFoundError(f"HWD 소스가 없음: {HWD_FILE} (third_party에 clone 필요)")
    if "hwd_official" not in sys.modules:
        spec = importlib.util.spec_from_file_location("hwd_official", HWD_FILE)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["hwd_official"] = mod
        spec.loader.exec_module(mod)
    return sys.modules["hwd_official"].Down_wt


# 저장된 가중치(best.pt)를 불러올 때 클래스 경로를 찾을 수 있도록, 소스가 있으면 미리 등록한다.
for _fn in (import_lsnet, import_down_wt):
    try:
        _fn()
    except FileNotFoundError:
        pass


# ----------------------------------------------------------------------------- SKA
def ska_torch(x: torch.Tensor, w: torch.Tensor) -> torch.Tensor:
    """lsnet/model/ska.py의 ska_fwd와 같은 계산 (순수 PyTorch, ONNX 내보내기 가능).

    out[n, c, i, j] = sum_{kh,kw} x[n, c, i+kh-p, j+kw-p] * w[n, c % wc, kh*ks+kw, i, j]  (범위 밖은 0)
    """
    n, ic, h, wd = x.shape
    wc, kk = w.shape[1], w.shape[2]
    ks = math.isqrt(int(kk))  # ONNX 트레이싱 중에는 shape 값이 텐서라 int로 바꾼다
    pad = (ks - 1) // 2
    w = w.to(x.dtype).repeat(1, ic // wc, 1, 1, 1)  # 채널 c → w[:, c % wc]
    xp = F.pad(x, (pad, pad, pad, pad))
    out = torch.zeros_like(x)
    for kh in range(ks):
        for kw in range(ks):
            out = out + xp[:, :, kh : kh + h, kw : kw + wd] * w[:, :, kh * ks + kw]
    return out


class SKAAuto(nn.Module):
    """GPU 학습에서는 원래 Triton SKA, CPU·ONNX 내보내기·트레이싱에서는 ska_torch."""

    def __init__(self, triton_ska: nn.Module):
        super().__init__()
        self.triton_ska = triton_ska

    def forward(self, x, w):
        if x.is_cuda and not torch.onnx.is_in_onnx_export() and not torch.jit.is_tracing():
            return self.triton_ska(x, w)
        return ska_torch(x, w)


# ----------------------------------------------------------------------------- LSNet 백본
def _load_lsnet_pretrained(net: nn.Module, variant: str) -> None:
    """Hugging Face jameslahm/<variant>의 ImageNet 가중치를 불러온다."""
    from huggingface_hub import hf_hub_download

    candidates = [(f"jameslahm/{variant}", "model.safetensors"), (f"jameslahm/{variant}", "pytorch_model.bin"),
                  ("jameslahm/lsnet", f"{variant}.pth")]
    sd, errors = None, []
    for repo, fname in candidates:
        try:
            path = hf_hub_download(repo, fname)
        except Exception as e:  # 파일 이름을 모르므로 차례로 시도
            errors.append(f"{repo}/{fname}: {type(e).__name__}")
            continue
        if path.endswith(".safetensors"):
            from safetensors.torch import load_file

            sd = load_file(path)
        else:
            sd = torch.load(path, map_location="cpu", weights_only=False)
            sd = sd.get("model", sd) if isinstance(sd, dict) else sd
        break
    if sd is None:
        raise RuntimeError("LSNet 사전 학습 가중치를 받지 못함:\n  " + "\n  ".join(errors))

    used = ("patch_embed.", "blocks1.", "blocks2.", "blocks3.")
    sd = {k: v for k, v in sd.items() if k.startswith(used)}
    missing, _ = net.load_state_dict(sd, strict=False)
    missing = [k for k in missing if k.startswith(used)]
    if missing:
        raise RuntimeError(f"LSNet 가중치에 빠진 키 {len(missing)}개: {missing[:5]} ...")


class LSNetBackbone(nn.Module):
    """[P3(/8), P4(/16), P5(/32)] 특징 리스트를 낸다. yaml 예: [-1, 1, LSNetBackbone, [[64,128,256], lsnet_t, True]]"""

    def __init__(self, variant: str = "lsnet_t", pretrained: bool = True):
        super().__init__()
        lsnet = import_lsnet()
        cfg = LSNET_CFGS[variant]
        net = lsnet.LSNet(img_size=224, patch_size=8, num_classes=0, **cfg)
        if pretrained:
            _load_lsnet_pretrained(net, variant)
        for m in net.modules():
            if isinstance(m, lsnet.LSConv):
                m.ska = SKAAuto(m.ska)
        self.patch_embed, self.blocks1, self.blocks2, self.blocks3 = net.patch_embed, net.blocks1, net.blocks2, net.blocks3
        self.out_channels = cfg["embed_dim"][:3]

    def forward(self, x):
        p3 = self.blocks1(self.patch_embed(x))
        p4 = self.blocks2(p3)
        p5 = self.blocks3(p4)
        return [p3, p4, p5]


# ----------------------------------------------------------------------------- HWD
class HWD(nn.Module):
    """공식 Down_wt(c1, c2)를 그대로 감싼다: Haar DWT(LL,HL,LH,HH) → 1x1 Conv+BN+ReLU, 크기 1/2.

    yaml에서 stride-2 Conv 자리에 [-1, 1, HWD, [c2]]로 쓴다 (parse_model이 c1, c2를 채움).
    """

    def __init__(self, c1: int, c2: int):
        super().__init__()
        self.m = import_down_wt()(c1, c2)

    def forward(self, x):
        # pytorch_wavelets의 역전파는 AMP(half 입력 + float 필터)에서 dtype 충돌이 난다.
        # 이 층만 AMP를 끄고 층 자신의 dtype으로 계산한다 (다른 층의 AMP는 그대로).
        # 학습(AMP)에서는 float32, 검증에서 모델 전체를 .half()로 바꾸면 half.
        dtype = self.m.conv_bn_relu[0].weight.dtype
        with torch.autocast(device_type=x.device.type, enabled=False):
            return self.m(x.to(dtype))
