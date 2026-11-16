import pytest

from coord_core.messages import CarState, LockKind, LockMsg, from_dict


def make_state(**kw):
    base = dict(car_id=1, seq=3, stamp=1.25, p=(0.5, -1.0), v=(0.2, 0.0), a_max=1.0,
                radius=0.2, heading=0.0, path_id=2, s=3.5)
    base.update(kw)
    return CarState(**base)


def test_car_state_round_trip():
    s = make_state()
    assert from_dict(s.to_dict()) == s


def test_lock_msg_round_trip():
    for msg in (
        LockMsg(LockKind.REQUEST, region=0, from_id=1, to_id=-1, epoch=2,
                eta_enter=3.0, eta_exit=4.0, stamp=1.0),
        LockMsg(LockKind.ACK, region=0, from_id=2, to_id=1, epoch=2, stamp=1.1),
        LockMsg(LockKind.RELEASE, region=0, from_id=1, to_id=-1, epoch=2, stamp=5.0),
    ):
        assert from_dict(msg.to_dict()) == msg


def test_ack_requires_destination():
    with pytest.raises(ValueError):
        LockMsg(LockKind.ACK, region=0, from_id=2, to_id=-1, epoch=1, stamp=0.0)


def test_request_requires_both_etas():
    with pytest.raises(ValueError):
        LockMsg(LockKind.REQUEST, region=0, from_id=1, to_id=-1, epoch=1, eta_enter=2.0,
                stamp=0.0)
    with pytest.raises(ValueError):
        LockMsg(LockKind.REQUEST, region=0, from_id=1, to_id=-1, epoch=1, eta_exit=2.0,
                stamp=0.0)


def test_messages_are_frozen():
    s = make_state()
    with pytest.raises(AttributeError):
        s.seq = 4
