"""Exhaustive bounded model check of the real LockClient (verification/lockcheck.py).

The CI-sized bounds run in seconds; larger ones are in docs/RESULTS_STAGE2.md:
    python -m verification.lockcheck --cars 2 --delay 3 --loss 2
"""

import pytest

import coord_core.lock.protocol as protocol
from verification.lockcheck import Violation, check


@pytest.mark.parametrize("cars,delay,loss,stalls", [(2, 1, 1, 0), (2, 1, 1, 8), (2, 2, 1, 0)])
def test_lock_is_safe_and_live_in_every_reachable_state(cars, delay, loss, stalls):
    stats = check(cars, delay, loss, stalls=stalls)
    assert stats["complete_runs"] > 0
    assert stats["states"] > 100


def test_checker_catches_a_receiver_that_never_defers(monkeypatch):
    monkeypatch.setattr(protocol.LockClient, "_contending", lambda self, rl: False)
    with pytest.raises(Violation, match="mutual exclusion"):
        check(2, 1, 0)


def test_checker_catches_granting_before_discovery(monkeypatch):
    """Cars that start inside the approach zone with empty peer tables (hil_cross_2)."""
    orig = protocol.LockClient.__init__

    def no_discovery(self, *a, **k):
        orig(self, *a, **k)
        self.discovery = 0.0

    monkeypatch.setattr(protocol.LockClient, "__init__", no_discovery)
    with pytest.raises(Violation, match="mutual exclusion"):
        check(2, 1, 0)
