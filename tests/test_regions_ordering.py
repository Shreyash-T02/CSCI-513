from coord_core.lock.ordering import priority
from coord_core.lock.regions import Region

R = Region(id=3, intervals={0: (5.0, 7.0)}, stop_offset=0.3)


def test_stop_line_and_approach():
    assert R.s_stop(0) == 4.7
    assert not R.in_approach(0, 2.69, horizon=2.0)
    assert R.in_approach(0, 2.7, horizon=2.0)
    assert R.in_approach(0, 4.99, horizon=2.0)
    assert not R.in_approach(0, 5.0, horizon=2.0)
    assert not R.in_approach(1, 4.0, horizon=2.0)


def test_inside_uses_the_footprint():
    assert not R.inside(0, 4.8, radius=0.2)      # front exactly at s_enter
    assert R.inside(0, 4.81, radius=0.2)
    assert R.inside(0, 7.19, radius=0.2)
    assert not R.inside(0, 7.2, radius=0.2)      # rear exactly at s_exit
    assert not R.inside(1, 6.0)


def test_passed():
    assert not R.passed(0, 7.1, radius=0.2)
    assert R.passed(0, 7.2, radius=0.2)
    assert not R.passed(1, 100.0)


def test_priority_breaks_ties_by_id():
    assert priority(1.0, 5) < priority(2.0, 0)
    assert priority(1.0, 0) < priority(1.0, 1)
