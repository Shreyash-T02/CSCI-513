import numpy as np
import pytest

from fastsim.channel import Channel, GilbertElliottLoss, LognormalDelay


def delivery_sequence(seed):
    ch = Channel(np.random.default_rng(seed), [0, 1, 2], delay="lognormal:0.04,0.12",
                 loss="ge:0.05,0.3")
    log = []
    for k in range(200):
        t = k * 0.05
        ch.send(("m", k), src=k % 3, dst=-1, t=t)
        for dst, msgs in sorted(ch.deliver(t).items()):
            log += [(round(t, 6), dst, m) for m in msgs]
    return log


def test_same_seed_same_delivery_sequence():
    assert delivery_sequence(7) == delivery_sequence(7)
    assert delivery_sequence(7) != delivery_sequence(8)


def test_lognormal_percentiles_match_target():
    rng = np.random.default_rng(0)
    model = LognormalDelay(0.04, 0.12)
    x = np.array([model.sample(rng) for _ in range(100_000)])
    assert np.percentile(x, 50) == pytest.approx(0.04, rel=0.05)
    assert np.percentile(x, 95) == pytest.approx(0.12, rel=0.05)


def test_gilbert_elliott_stationary_loss():
    rng = np.random.default_rng(1)
    model = GilbertElliottLoss(0.02, 0.3, loss_good=0.01, loss_bad=0.8)
    drops = np.array([model.drop(rng) for _ in range(200_000)])
    assert drops.mean() == pytest.approx(model.stationary_loss, rel=0.05)


def test_broadcast_draws_independently_per_receiver():
    ch = Channel(np.random.default_rng(3), list(range(5)), delay="uniform:0.0,1.0")
    ch.send("hello", src=0, dst=-1, t=0.0)
    assert ch.stats.sent == 4
    times = sorted(d for d in ch.stats.delays)
    assert len(set(times)) == 4


def test_unicast_and_reordering():
    ch = Channel(np.random.default_rng(0), [0, 1], delay="const:0.1")
    ch.send("late", src=0, dst=1, t=0.0)
    assert ch.deliver(0.05) == {}
    assert ch.deliver(0.1) == {1: ["late"]}
    ch2 = Channel(np.random.default_rng(0), [0, 1], delay="uniform:0.0,0.5")
    for k in range(50):
        ch2.send(k, src=0, dst=1, t=0.0)
    got = ch2.deliver(1.0)[1]
    assert sorted(got) == list(range(50)) and got != list(range(50))


def test_bad_spec_raises():
    with pytest.raises(ValueError):
        Channel(np.random.default_rng(0), [0, 1], delay="gamma:1")
