"""Requirements for three-car experiments on real roads at the supplied scale."""
from itertools import combinations
import unittest

import run
import numpy as np

from campus.map_sites import roads, site_report
from campus.scene import ROOT, definition
from campus.validation import check_routes
from coord_core.config import load_params


class ScaledIntersectionTests(unittest.TestCase):
    def test_scaled_selection_uses_wide_connected_source_roads_and_retains_full_site(self):
        full = site_report('intersection')
        scaled = site_report('intersection', 'scaled')
        np.testing.assert_allclose(full['center'], [-206.7, -133.8, 0.])
        np.testing.assert_allclose(scaled['center'], [29.95, -35.66, 0.])
        source = roads('scaled')
        for index in (18, 124, 134, 142):
            road = source[index]
            self.assertTrue(any(np.linalg.norm(np.array(p)-scaled['center'][:2]) < 1e-8
                                for p in road['points']))
            self.assertGreaterEqual(road['model_width_m'], 1.1)

    def test_complete_routes_fit_with_initial_goal_and_request_clearance(self):
        params = load_params(ROOT / 'config/params.yaml')
        required = 2*params.vehicle.radius + params.cbf.d_min
        for name in ('intersection', 'delay_window'):
            report = check_routes(name, spacing=.025, map_profile='scaled')
            self.assertTrue(report['pass'], report)
            scenario, extra = definition(name, 'scaled')
            region, = scenario.regions
            self.assertEqual(extra['map_site']['map_scale'], .1)
            for car in scenario.cars:
                self.assertGreaterEqual(car.s0, 0.)
                self.assertTrue(region.crosses(car.path))
                self.assertGreater(scenario.paths[car.path].length,
                                   region.s_exit(car.path) + params.vehicle.radius)
            for a, b in combinations(scenario.cars, 2):
                pa, pb = scenario.paths[a.path], scenario.paths[b.path]
                self.assertGreater(np.linalg.norm(np.array(pa.pos(a.s0))-pb.pos(b.s0)), required)
                goals_gap = np.linalg.norm(np.array(pa.pos(pa.length))-pb.pos(pb.length))
                self.assertGreater(goals_gap, required)

    def test_sampled_pair_conflicts_are_fully_inside_admission_region(self):
        """A tight-looking box can miss conflicts at this oblique mapped junction."""
        scenario, _ = definition('intersection', 'scaled')
        params = load_params(ROOT / 'config/params.yaml')
        region, = scenario.regions
        sampled = {}
        for pid, path in scenario.paths.items():
            samples = np.linspace(0., path.length, int(np.ceil(path.length/.025))+1)
            sampled[pid] = (np.array([path.pos(s) for s in samples]),
                            np.array([region.inside(pid, s, params.vehicle.radius) for s in samples]))
        for a, b in combinations(sampled, 2):
            xy, inside = sampled[a]
            uv, other_inside = sampled[b]
            conflicts = np.linalg.norm(xy[:, None]-uv[None, :], axis=2) < (
                2*params.vehicle.radius + params.cbf.d_min)
            uncovered = conflicts & ~(inside[:, None] & other_inside[None, :])
            self.assertFalse(uncovered.any(), (a, b, int(uncovered.sum())))
