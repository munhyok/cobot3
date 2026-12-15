"""retarget_variants 의 순수 함수 테스트 (ml .venv, pxr 불필요)."""
from _common import run_all

import retarget_variants as rt


def test_assign_unique_when_enough():
    refs = [f"../../strawberries/berry_{i:03d}.usd" for i in range(5)]
    files = [f"berry_{i:03d}.usd" for i in range(100)]
    m = rt.assign_berries(refs + refs[:2], files, seed=0)
    assert set(m) == set(refs) and len(set(m.values())) == 5
    assert m == rt.assign_berries(refs, files, seed=0)


def test_new_ref():
    from pathlib import Path
    assert rt.new_ref("berry_042.usd", Path("/w/strawberries_v2train"), Path("/w/variants/v2_ripe4")) == \
        "../../strawberries_v2train/berry_042.usd"
    assert rt.new_ref("berry_042.usd", Path("/s/rt/strawberries_x"), Path("/s/rt/variants_x")) == "../strawberries_x/berry_042.usd"


def test_rebase_ref_keeps_target():
    # 사본이 다른 깊이에 있어도 원래 가리키던 파일을 가리켜야 한다 (스모크 점검: strawberry_plant.usd 를 못 엶)
    from pathlib import Path
    ref = "../../../ros_ws/src/Hoteasik/isaac/world/strawberry_plant.usd"
    out = rt.rebase_ref(ref, Path("/h/cobot3/world/variants/v2"), Path("/tmp/s/variants_check"))
    assert (Path("/tmp/s/variants_check") / out).resolve() == Path("/h/cobot3/ros_ws/src/Hoteasik/isaac/world/strawberry_plant.usd")
    assert rt.rebase_ref("/abs/x.usd", Path("/a"), Path("/b")) == "/abs/x.usd"


if __name__ == "__main__":
    run_all(globals())
