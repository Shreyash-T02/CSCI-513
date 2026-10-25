"""Deterministic, scripted message sequences for the lock protocol (PLAN_STAGE1 T5)."""

from coord_core.cbf_api import PeerView
from coord_core.config import load_params
from coord_core.lock.protocol import LockClient, LockState
from coord_core.lock.regions import Region
from coord_core.messages import LockKind, LockMsg

P = load_params()
REGION = Region(id=0, intervals={0: (5.0, 7.0), 1: (5.0, 7.0), 2: (5.0, 7.0)},
                stop_offset=0.3)
RADIUS = 0.2
G, I, W = LockState.GRANTED, LockState.INSIDE, LockState.WAITING_ACKS


class Car:
    def __init__(self, cid, s, eta_enter):
        self.cid, self.path_id, self.s = cid, cid, s
        self.eta_enter = eta_enter
        self.client = LockClient(cid, [REGION], P)
        self.inbox: list[LockMsg] = []
        self.known = True
        self.stop_line = None

    def eta(self, region):
        return (self.eta_enter, self.eta_enter + 2.0)

    def view(self):
        return PeerView(car_id=self.cid, p=(0.0, 0.0), v=(0.0, 0.0), radius=RADIUS,
                        tau=0.05, margin=0.0, known=self.known, path_id=self.path_id,
                        s=self.s)

    @property
    def state(self):
        return self.client.state(0)


def tick(t, cars, drop=lambda m: False):
    """Every car steps once; messages are delivered at the start of the next tick."""
    outgoing = []
    for car in cars:
        peers = [c.view() for c in cars if c is not car]
        inbox, car.inbox = car.inbox, []
        car.stop_line, out, _ = car.client.step(t, car.path_id, car.s, RADIUS, car.eta,
                                                peers, inbox)
        outgoing += [(car.cid, m) for m in out]
    for src, m in outgoing:
        for car in cars:
            if car.cid != src and (m.to_id in (-1, car.cid)) and not drop(m):
                car.inbox.append(m)
    return outgoing


def run(cars, t0, t1, dt=0.05, drop=lambda m: False):
    t = t0
    while t < t1 - 1e-9:
        tick(t, cars, drop)
        t += dt
    return t


def test_single_car_is_granted_after_its_own_request():
    car = Car(0, s=3.0, eta_enter=2.0)
    out = tick(0.0, [car])
    assert [m.kind for _, m in out] == [LockKind.REQUEST]
    assert car.state is G
    assert car.stop_line is None


def test_far_car_keeps_stop_line_but_does_not_request():
    car = Car(0, s=0.0, eta_enter=5.0)
    out = tick(0.0, [car])
    assert out == []
    assert car.state is LockState.IDLE
    assert car.stop_line.s_stop == 4.7


def test_earlier_eta_goes_first_later_waits_for_release():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=3.0, eta_enter=1.5)
    run([a, b], 0.0, 0.5)
    assert a.state is G and b.state is W and b.stop_line is not None
    a.s = 6.0
    run([a, b], 0.5, 1.0)
    assert a.state is I and b.state is W
    a.s = 7.3
    run([a, b], 1.0, 1.2)
    assert a.state is LockState.RELEASED
    assert b.state is G and b.stop_line is None


def test_equal_etas_lower_id_first():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=3.0, eta_enter=1.0)
    run([b, a], 0.0, 0.5)
    assert a.state is G and b.state is W


def test_lost_ack_is_recovered_by_resend_and_no_entry_without_it():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=0.0, eta_enter=9.0)   # b idle, far
    acks_dropped = {"n": 0}

    def drop_first_acks(m):
        if m.kind is LockKind.ACK and acks_dropped["n"] < 3:
            acks_dropped["n"] += 1
            return True
        return False

    t = 0.0
    for _ in range(4):                       # three ACKs lost in a row
        tick(t, [a, b], drop_first_acks)
        assert a.state is W and a.stop_line is not None
        t += 0.05
    run([a, b], t, t + 1.0, drop=drop_first_acks)
    assert acks_dropped["n"] == 3
    assert a.state is G


def test_stale_ack_from_old_epoch_is_rejected():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=0.0, eta_enter=9.0)
    tick(0.0, [a, b], drop=lambda m: True)               # epoch 1 REQUEST lost
    client = a.client
    rl = client.locks[0]
    assert rl.epoch == 1
    rl.epoch = 2                                         # pretend a new epoch started
    stale = LockMsg(LockKind.ACK, region=0, from_id=1, to_id=0, epoch=1, stamp=0.05)
    client.step(0.05, a.path_id, a.s, RADIUS, a.eta, [b.view()], [stale])
    assert a.state is W and 1 not in rl.acks


def test_unknown_contender_keeps_car_at_stop_line():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=0.0, eta_enter=9.0)
    b.known = False
    _, _, status = a.client.step(0.0, a.path_id, a.s, RADIUS, a.eta, [b.view()], [])
    run([a, b], 0.05, 2.0)
    assert a.state is W and a.stop_line is not None
    assert status["fail_safe"]
    b.known = True
    run([a, b], 2.0, 2.5)
    assert a.state is G


def test_lease_expired_holder_still_inside_blocks_the_next_car():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=3.0, eta_enter=2.0)
    run([a, b], 0.0, 0.3)
    assert a.state is G
    a.s = 6.0                                     # a is inside and stalls there
    run([a, b], 0.3, 10.0)                        # far past a's lease
    assert a.state is I
    assert b.state is W and b.stop_line is not None


def test_peer_dead_reckoned_out_of_region_still_counts_until_it_reports_leaving():
    """Regression (property seed 5): extrapolating a holder past s_exit must not let the
    next car in while the holder itself still reports being inside."""
    a, b = Car(0, s=6.9, eta_enter=0.0), Car(1, s=4.7, eta_enter=1.0)
    a.client.locks[0].state = I
    a.client.locks[0].epoch = 1
    a_view = PeerView(car_id=0, p=(0.0, 0.0), v=(0.5, 0.0), radius=RADIUS, tau=0.3,
                      margin=0.0, known=True, path_id=0, s=7.3, s_meas=6.9)
    _, out, _ = b.client.step(0.0, b.path_id, b.s, RADIUS, b.eta, [a_view], [])
    req = [m for m in out if m.kind is LockKind.REQUEST][0]
    a.client.step(0.05, a.path_id, a.s, RADIUS, a.eta, [b.view()], [req])
    assert b.state is W
    _, _, status = b.client.step(0.1, b.path_id, b.s, RADIUS, b.eta, [a_view], [])
    assert b.state is W and status["regions"][0]["missing"] == [0]


def test_car_that_acked_while_idle_is_ordered_after_that_request():
    """b ACKs a while idle, then requests with an *earlier* own ETA. Without the
    causality bump both cars would wait for each other."""
    a, b = Car(0, s=3.0, eta_enter=5.0), Car(1, s=0.0, eta_enter=1.0)
    run([a, b], 0.0, 0.2)
    assert a.state is G                           # b was idle and ACKed at once
    b.s = 3.0                                     # b now approaches, own ETA 1.0 < 5.0
    run([a, b], 0.2, 1.0)
    assert a.state is G and b.state is W          # no deadlock, a keeps its turn
    assert b.client.locks[0].eta_enter > 5.0
    a.s = 7.3
    run([a, b], 1.0, 1.5)
    assert b.state is G
