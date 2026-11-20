"""Exercise the campus runtime's separately vendored grant/discovery fixes."""
import unittest

import run  # isolated campus imports
from coord_core.config import load_params
from coord_core.lock.protocol import LockClient, LockState
from coord_core.lock.regions import Region


class CampusLockTests(unittest.TestCase):
    def test_discovery_then_commit_survives_expiry_until_reported_exit(self):
        params = load_params()
        region = Region(0, {0: (5., 7.)}, stop_offset=.3)
        client = LockClient(0, [region], params)
        eta = lambda _: (1., 3.)
        line, _, _ = client.step(0., 0, 3., .2, eta, [], [], v=0.)
        self.assertIsNotNone(line)
        self.assertEqual(client.state(0), LockState.WAITING_ACKS)
        discovery = params.network.tau_max + 1/params.rates.state_rate_hz
        client.step(discovery, 0, 3., .2, eta, [], [], v=0.)
        self.assertEqual(client.state(0), LockState.GRANTED)
        lease = client.locks[0].lease_until
        # Outside, and stationary, but positive in-flight commands can carry it in.
        client.step(lease+1., 0, 4.74, .2, eta, [], [], v=0.)
        self.assertEqual(client.state(0), LockState.INSIDE)
        client.step(lease+2., 0, 7.21, .2, eta, [], [], v=0.)
        self.assertEqual(client.state(0), LockState.RELEASED)
