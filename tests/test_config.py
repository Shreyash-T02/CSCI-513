import pytest

from coord_core.config import Params, load_params


def test_default_file_loads():
    p = load_params()
    assert isinstance(p, Params)
    assert p.rates.control_rate_hz == 20
    assert p.network.tau_max == 0.5
    assert p.lock.fail_safe_on_unknown is True


def test_override_changes_one_value():
    base = load_params()
    p = load_params(overrides={"network.tau_max": 0.3})
    assert p.network.tau_max == 0.3
    assert p.cbf == base.cbf
    assert p.vehicle == base.vehicle


def test_nested_dict_override():
    p = load_params(overrides={"cbf": {"d_min": 0.5}})
    assert p.cbf.d_min == 0.5
    assert p.cbf.alpha == 1.0


def test_unknown_key_raises():
    with pytest.raises(KeyError):
        load_params(overrides={"network.tau_maxx": 0.3})
    with pytest.raises(KeyError):
        load_params(overrides={"nope.tau_max": 0.3})


def test_drive_defaults_to_mecanum_and_is_validated():
    assert load_params().vehicle.drive == "mecanum"
    assert load_params(overrides={"vehicle.drive": "ackermann"}).vehicle.drive == "ackermann"
    with pytest.raises(ValueError):
        load_params(overrides={"vehicle.drive": "tank"})


def test_params_are_frozen():
    p = load_params()
    with pytest.raises(AttributeError):
        p.cbf.d_min = 1.0
