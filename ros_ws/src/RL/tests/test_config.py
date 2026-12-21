import pytest

from hrl_harvest.config import SELECTABLE, HrlConfig, Option, load_config


def test_defaults_match_spec():
    c = load_config()
    assert isinstance(c, HrlConfig)
    assert c.d_min == 0.25
    assert c.d_max == 1.0
    assert c.min_camera_above == 0.02
    assert c.cut_threshold_rad == 1.130
    assert c.grade_bounds == (0.0, 0.30, 0.60)


def test_selectable_excludes_retract():
    assert Option.RETRACT not in SELECTABLE
    assert len(SELECTABLE) == 3


def test_option_from_string():
    assert Option("push") is Option.PUSH
    with pytest.raises(ValueError):
        Option("bogus")
