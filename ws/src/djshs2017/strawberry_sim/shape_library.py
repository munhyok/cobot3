"""D4 윤곽에서 추정한 정규화 형상. RGB 전용 표본의 절대 크기는 사용하지 않는다."""
from functools import lru_cache
import json
from pathlib import Path

import numpy as np

from strawberry_mesh import FruitShape, random_shape

PROFILE_FILE = Path(__file__).resolve().parent / "third_party" / "d4_profiles" / "profiles.json"


@lru_cache(maxsize=1)
def d4_profiles() -> tuple:
    data = json.loads(PROFILE_FILE.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1 or not data.get("profiles"):
        raise ValueError(f"Invalid D4 profile bank: {PROFILE_FILE}")
    profiles = data["profiles"]
    ids = set()
    for profile in profiles:
        if profile["id"] in ids:
            raise ValueError("Duplicate D4 profile id")
        ids.add(profile["id"])
        for key in ("p", "q", "aspect"):
            if not np.isfinite(profile[key]) or profile[key] <= 0:
                raise ValueError(f"Invalid D4 {key}: {profile['id']}")
    return tuple(profiles)


def sample_shape(rng: np.random.Generator, source: str = "d4") -> FruitShape:
    if source == "procedural":
        return random_shape(rng)
    if source != "d4":
        raise ValueError(f"Unknown shape source: {source}")
    profile = d4_profiles()[int(rng.integers(len(d4_profiles())))]
    # 이 크기는 단위 기준일 뿐. plant_model 이 최종 중량과 생육률로 다시 맞춘다.
    return FruitShape(radius=0.015, length=0.030 * profile["aspect"], p=profile["p"], q=profile["q"],
                      lobe_amp=0.0, noise=[], sun_dir=float(rng.uniform(0, 2 * np.pi)),
                      source="d4", profile_id=profile["id"])
