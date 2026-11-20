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
D = P.network.tau_max + 1.0 / P.rates.state_rate_hz     # discovery wait before any grant


class Car:
    def __init__(self, cid, s, eta_enter):
        self.cid, self.path_id, self.s = cid, cid, s
        self.eta_enter = eta_enter
        self.client = LockClient(cid, [REGION], P)
        self.inbox: list[LockMsg] = []
        self.known = True
        self.stop_line = None
        self.v = 0.0                     # own speed, for the commit-point check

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
                                                peers, inbox, v=car.v)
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


def test_single_car_is_granted_after_its_own_request_and_discovery():
    car = Car(0, s=3.0, eta_enter=2.0)
    out = tick(0.0, [car])
    assert [m.kind for _, m in out] == [LockKind.REQUEST]
    assert car.state is W and car.stop_line is not None      # still discovering
    run([car], 0.05, D + 0.05)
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
    run([a, b], 0.0, D + 0.25)
    assert a.state is G and b.state is W and b.stop_line is not None
    a.s = 6.0
    run([a, b], D + 0.25, D + 0.75)
    assert a.state is I and b.state is W
    a.s = 7.3
    run([a, b], D + 0.75, D + 0.95)
    assert a.state is LockState.RELEASED
    assert b.state is G and b.stop_line is None


def test_equal_etas_lower_id_first():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=3.0, eta_enter=1.0)
    run([b, a], 0.0, D + 0.25)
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
    run([a, b], 0.0, D + 0.1)
    assert a.state is G
    a.s = 6.0                                     # a is inside and stalls there
    run([a, b], D + 0.1, 10.0)                    # far past a's lease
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
    run([a, b], 0.0, D + 0.1)
    assert a.state is G                           # b was idle and ACKed at once
    b.s = 3.0                                     # b now approaches, own ETA 1.0 < 5.0
    run([a, b], D + 0.1, D + 0.9)
    assert a.state is G and b.state is W          # no deadlock, a keeps its turn
    assert b.client.locks[0].eta_enter > 5.0
    a.s = 7.3
    run([a, b], D + 0.9, 2 * D + 1.0)
    assert b.state is G


def test_no_grant_before_discovery_when_cars_start_inside_the_approach_zone():
    """Startup race (found with hil_cross_2): two cars request at t = 0, before either has
    heard any message. With an empty peer table neither sees a contender, so without a
    discovery wait both are GRANTED at once. Messages here take 2 ticks (0.1 s) and the
    peer states arrive after 0.2 s, both well inside tau_max."""
    a, b = Car(0, 4.5, eta_enter=1.0), Car(1, 4.5, eta_enter=1.1)
    cars, pending, t, dt = [a, b], [], 0.0, 0.05
    granted_at = {}
    while t < 3.0:
        for car in cars:
            peers = [c.view() for c in cars if c is not car] if t >= 0.2 else []
            inbox = [m for (due, dst, m) in pending if dst == car.cid and due <= t + 1e-9]
            car.stop_line, out, _ = car.client.step(t, car.path_id, car.s, RADIUS, car.eta,
                                                    peers, inbox)
            pending = [(due, dst, m) for (due, dst, m) in pending
                       if not (dst == car.cid and due <= t + 1e-9)]
            for m in out:
                for other in cars:
                    if other is not car and m.to_id in (-1, other.cid):
                        pending.append((t + 2 * dt, other.cid, m))
            if car.state in (G, I):
                granted_at.setdefault(car.cid, t)
        holders = [c.cid for c in cars if c.state in (G, I)]
        assert len(holders) <= 1, f"two holders {holders} at t={t:.2f}"
        t += dt
    assert granted_at.get(0) is not None and 1 not in granted_at   # earlier ETA goes first
    assert granted_at[0] >= P.network.tau_max - 1e-9                # only after discovery


def stopping_distance(v):
    """Distance a car at speed v covers before it can stop: actuation delay, then brake."""
    T = P.vehicle.t_act
    return v*T + 0.5*P.vehicle.a_max*T*T + (v+P.vehicle.a_max*T)**2/(2*P.vehicle.a_brake)


def test_granted_car_past_its_commit_point_keeps_the_grant_after_the_lease():
    """Regression (CBF reference encounter, intersection_N seed 1): car 2's lease ran out
    at 16.55 s while the CBF held it 0.03 m short of the region at 0.164 m/s. It could no
    longer stop outside (0.30 s actuation delay), gave the grant back, car 3 was granted
    and car 2 rolled in anyway. A GRANTED car that cannot stop before the region is
    committed: its lease must not expire and nobody else may be granted."""
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=3.0, eta_enter=2.0)
    t = run([a, b], 0.0, D + 0.1)
    assert a.state is G and b.state is W
    lease = a.client.locks[0].lease_until
    a.v = 0.164
    a.s = REGION.s_enter(0) - RADIUS - 0.03
    assert not REGION.inside(0, a.s, RADIUS)                  # still physically outside
    assert a.s + stopping_distance(a.v) >= REGION.s_enter(0) - RADIUS   # cannot stop
    sent = []
    while t < lease + 3.0:
        sent += [m for src, m in tick(t, [a, b]) if src == a.cid]
        t += 0.05
    assert a.state in (G, I)
    assert not any(m.kind is LockKind.RELEASE for m in sent)
    assert b.state is W and b.stop_line is not None
    a.s = 7.3                                                 # a clears the region
    b.eta_enter = t + 1.0                                     # b's ETA as of now
    run([a, b], t, t + 0.3)
    assert a.state is LockState.RELEASED and b.state is G


def test_granted_car_that_can_still_stop_gives_the_grant_back_when_the_lease_ends():
    a, b = Car(0, s=3.0, eta_enter=1.0), Car(1, s=3.0, eta_enter=2.0)
    t = run([a, b], 0.0, D + 0.1)
    assert a.state is G
    lease = a.client.locks[0].lease_until
    a.v = 0.05
    a.s = REGION.s_enter(0) - RADIUS - 0.30
    assert a.s + stopping_distance(a.v) < REGION.s_enter(0) - RADIUS
    run([a, b], t, lease + 1.0)
    assert a.state is W and a.stop_line is not None
    assert b.state is G


def test_occupied_uses_the_peers_reported_position_not_dead_reckoning():
    """A peer that reports being inside blocks the grant even if dead reckoning has
    already carried it past the exit (and even if it ACKed)."""
    a = Car(0, s=3.0, eta_enter=1.0)
    _, out, _ = a.client.step(0.0, a.path_id, a.s, RADIUS, a.eta, [], [])
    epoch = a.client.locks[0].epoch
    ack = LockMsg(LockKind.ACK, region=0, from_id=1, to_id=0, epoch=epoch, stamp=0.05)
    inside_peer = PeerView(car_id=1, p=(0.0, 0.0), v=(0.0, 0.5), radius=RADIUS, tau=0.3,
                           margin=0.0, known=True, path_id=1, s=7.5, s_meas=6.0)
    _, _, status = a.client.step(0.05, a.path_id, a.s, RADIUS, a.eta, [inside_peer], [ack])
    t = 0.05
    while t < D + 0.5:
        t += 0.05
        _, _, status = a.client.step(t, a.path_id, a.s, RADIUS, a.eta, [inside_peer], [])
    assert a.state is W
    assert status["regions"][0]["missing"] == []
    assert status["regions"][0]["occupied"] == [1]
    # And the other way round: dead reckoning into the region does not block a peer
    # that still reports itself outside.
    outside_peer = PeerView(car_id=1, p=(0.0, 0.0), v=(0.0, 0.5), radius=RADIUS, tau=0.3,
                            margin=0.0, known=True, path_id=1, s=5.2, s_meas=4.7)
    a.client.step(t + 0.05, a.path_id, a.s, RADIUS, a.eta, [outside_peer], [])
    assert a.state is G


def test_positive_commands_in_flight_commit_even_when_displacement_only_check_would_release():
    """Acceleration increases both delayed travel AND subsequent braking distance.

    At 0.1 m/s the displacement-only amendment would allow release with 0.09 m
    room. Six queued +1 m/s² steps reach 0.4 m/s, needing 0.175 m total to stop.
    """
    a, b = Car(0, s=3., eta_enter=1.), Car(1, s=3., eta_enter=2.)
    t = run([a, b], 0., D + .1)
    lease = a.client.locks[0].lease_until
    a.v = .1
    a.s = REGION.s_enter(0) - RADIUS - .09
    assert (a.v*P.vehicle.t_act + .5*P.vehicle.a_max*P.vehicle.t_act**2
            + a.v**2/(2*P.vehicle.a_brake)) < .09
    assert stopping_distance(a.v) > .09
    run([a, b], t, lease + 1.)
    assert a.state is I and b.state is W


def test_stopped_car_can_be_committed_by_pending_positive_acceleration():
    a, b = Car(0, s=3., eta_enter=1.), Car(1, s=3., eta_enter=2.)
    t = run([a, b], 0., D + .1)
    lease = a.client.locks[0].lease_until
    a.s = REGION.s_enter(0) - RADIUS - .06
    assert a.v == 0.
    run([a, b], t, lease + 1.)
    assert a.state is I and b.state is W
