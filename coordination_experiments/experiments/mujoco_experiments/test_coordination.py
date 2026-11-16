"""Closed-loop physics, communication isolation, events and verdict checks."""
import unittest

import mujoco
import numpy as np

from coord_scene import SCENES, definition
from coord_core.config import load_params
from coord_runner import MuJoCoExperiment


def experiment(name='intersection', **kwargs):
    scenario, extra = definition(name)
    backend = kwargs.pop('backend', 'legacy')
    params = load_params(overrides={'cbf.backend': backend})
    network = extra.get('network', {})
    return MuJoCoExperiment(scenario, extra, params,
                            delay=kwargs.pop('delay', network.get('delay', 'const:0')),
                            loss=kwargs.pop('loss', network.get('loss', 'none')), **kwargs)


class CoordinationTests(unittest.TestCase):
    def test_all_four_scenes_have_three_dynamic_cars_and_real_controllers(self):
        for name in SCENES:
            with self.subTest(scene=name):
                world = experiment(name)
                summary = world.run(duration=.5)
                self.assertEqual(world.model.nq, 9)
                self.assertEqual(world.model.nu, 9)
                self.assertEqual(set(world.runners), {0, 1, 2})
                self.assertTrue(summary['cbf_connected'])
                self.assertTrue(summary['scheduler_connected'])
                self.assertFalse(summary['hardware_connected'])
                self.assertTrue(summary['finite_state'])
                self.assertGreater(summary['messages']['sent'], 0)
                self.assertFalse(summary['pass'])  # A short preview is not a successful test.

    def test_dropped_messages_do_not_leak_peer_truth(self):
        world = experiment(loss='bernoulli:1')
        summary = world.run(duration=1.)
        self.assertEqual(summary['messages']['delivered'], 0)
        self.assertGreater(summary['messages']['dropped'], 0)
        for runner in world.runners.values():
            self.assertEqual(runner.agent.peers.ids(), [])

    def test_physical_motion_obeys_explicit_command_delay(self):
        before_delay = experiment()
        initial = before_delay.data.qpos.copy()
        before_delay.run(duration=.25)
        np.testing.assert_allclose(before_delay.data.qpos, initial, atol=1e-12)
        after_delay = experiment()
        after_delay.run(duration=.6)
        self.assertGreater(after_delay.data.qpos[after_delay.qpos[0][0]], initial[0])

    def test_same_seed_reproduces_physics_and_messages(self):
        one, two = experiment(seed=7, delay='lognormal:0.05,0.15'), experiment(seed=7, delay='lognormal:0.05,0.15')
        one.run(duration=2.)
        two.run(duration=2.)
        np.testing.assert_array_equal(one.data.qpos, two.data.qpos)
        self.assertEqual(one.rows, two.rows)

    def test_shaili_urdf_meshes_are_present_on_all_three_cars(self):
        world = experiment()
        self.assertEqual(world.model.nmesh, 9)
        for cid in range(3):
            gid = mujoco.mj_name2id(world.model, mujoco.mjtObj.mjOBJ_GEOM,
                                   f'car{cid}_shaili_base_link_0')
            self.assertGreaterEqual(gid, 0)
            self.assertEqual(world.model.geom_type[gid], mujoco.mjtGeom.mjGEOM_MESH)
            self.assertEqual(world.model.geom_contype[gid], 0)
            self.assertEqual(world.model.geom_conaffinity[gid], 0)

    def test_urdf_appearance_preserves_planar_dynamics(self):
        meshes = experiment(visual_model='shaili')
        primitives = experiment(visual_model='primitive')
        meshes.run(duration=2.)
        primitives.run(duration=2.)
        np.testing.assert_array_equal(meshes.data.qpos, primitives.data.qpos)
        np.testing.assert_array_equal(meshes.model.body_mass, primitives.model.body_mass)

    def test_overlap_is_reported_even_if_no_contact_is_resolved_yet(self):
        world = experiment()
        world.data.qpos[world.qpos[0][:2]] = [0, 0]
        world.data.qpos[world.qpos[1][:2]] = [.1, 0]
        world.record_physics()
        summary = world.summary()
        self.assertGreater(summary['disc_overlap_episodes'], 0)
        self.assertLess(summary['min_clearance_m'], 0)
        self.assertGreater(summary['region_overlap_seconds'], 0)
        self.assertFalse(summary['safety_pass'])
        self.assertFalse(summary['pass'])

    def test_delay_window_is_actually_exercised_with_all_peers_discovered(self):
        summary = experiment('delay_window').run(duration=3.)
        self.assertTrue(summary['case_exercised'])
        self.assertEqual(len(summary['first_request_times']), 3)
        self.assertLessEqual(summary['first_request_span_s'], .15)
        self.assertTrue(summary['peer_discovery_pass'])

    def test_request_before_peer_discovery_fails_the_precondition(self):
        world = experiment()
        world.data.qpos[world.qpos[0][:2]] = [-2.5, -.4]
        summary = world.run(duration=.05)
        self.assertFalse(summary['peer_discovery_pass'])
        self.assertEqual(summary['peer_ids_at_first_request'][0], [])
        self.assertFalse(summary['pass'])

    def test_hard_braking_uses_actual_motion_and_preserves_candidate_clearance(self):
        world = experiment('hard_brake', backend='lane_qp')
        summary = world.run()
        self.assertGreater(summary['leader_speed_at_brake_mps'], .1)
        self.assertTrue(summary['objective_pass'])
        self.assertGreaterEqual(summary['min_clearance_m'], 0)
        self.assertTrue(summary['safety_pass'])
        self.assertTrue(summary['pass'])


if __name__ == '__main__':
    unittest.main()
