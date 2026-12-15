import os

import pytest

from hrl_harvest.config import Option
from hrl_harvest.naming import export_checkpoint, find_option_checkpoints, run_name


def test_run_name_format():
    assert run_name(2, "observe", 3) == "pc2_observe_seed3"
    assert run_name(1, Option.APPROACH, 0) == "pc1_approach_seed0"


@pytest.mark.parametrize("pc", [1, 2])
@pytest.mark.parametrize("opt", list(Option))
def test_any_pc_any_option(pc, opt):
    assert run_name(pc, opt, 0) == f"pc{pc}_{opt.value}_seed0"


@pytest.mark.parametrize("opt", ["oc_named", "oc_pure2", "oc_pure4"])
def test_oc_names_allowed(opt):
    assert run_name(1, opt, 5) == f"pc1_{opt}_seed5"


def test_invalid_pc_raises():
    with pytest.raises(ValueError):
        run_name(3, "push", 0)


def test_export_refuses_overwrite(tmp_path):
    a = tmp_path / "a.pt"
    b = tmp_path / "b.pt"
    a.write_bytes(b"first")
    b.write_bytes(b"second")
    shared = tmp_path / "shared"
    out = export_checkpoint(a, shared, "pc1_push_seed0")
    assert out == shared / "pc1_push_seed0.pt"
    with pytest.raises(FileExistsError):
        export_checkpoint(b, shared, "pc1_push_seed0")
    assert out.read_bytes() == b"first"


def test_find_latest_per_option(tmp_path):
    old = tmp_path / "pc1_push_seed0.pt"
    new = tmp_path / "pc2_push_seed1.pt"
    old.write_bytes(b"x")
    new.write_bytes(b"y")
    os.utime(old, (1000, 1000))
    os.utime(new, (2000, 2000))
    (tmp_path / "pc1_oc_named_seed0.pt").write_bytes(b"z")
    found = find_option_checkpoints(tmp_path, [Option.PUSH, Option.OBSERVE])
    assert found == {Option.PUSH: new}
