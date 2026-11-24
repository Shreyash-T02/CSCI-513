"""Completion regression and explicit activation boundary for the new model."""
import unittest

import run
from campus.scene import ROOT, definition
from campus.runner import MuJoCoExperiment
from coord_core.config import load_params


class PathModelTests(unittest.TestCase):
    def test_scaled_intersection_and_delay_finish_with_original_safety_parameters(self):
        params = load_params(ROOT / 'config/params.yaml', overrides={'cbf.backend': 'lane_qp'})
        for name in ('intersection', 'delay_window'):
            scenario, extra = definition(name, 'scaled')
            world = MuJoCoExperiment(scenario, extra, params, seed=3, map_profile='scaled',
                                     visual_model='primitive', delay=extra['network']['delay'])
            result = world.run()
            self.assertTrue(result['pass'], result)
            self.assertEqual(result['finished_car_ids'], [0, 1, 2])
            self.assertGreaterEqual(result['min_body_gap_m'], params.cbf.d_min)
            self.assertEqual(result['physical_contact_steps'], 0)
            self.assertEqual(result['region_overlap_seconds'], 0.)
            self.assertEqual(result['lane_motion_model'], 'forward_lane_stopping_tubes')

    def test_unvalidated_cases_keep_the_existing_controller_model(self):
        params = load_params(ROOT / 'config/params.yaml', overrides={'cbf.backend': 'lane_qp'})
        scenario, extra = definition('hard_brake', 'scaled')
        world = MuJoCoExperiment(scenario, extra, params, map_profile='scaled', visual_model='primitive')
        self.assertTrue(all(r.agent.public_routes is None for r in world.runners.values()))
        self.assertEqual(world.summary()['lane_motion_model'], 'cartesian_handoff')
