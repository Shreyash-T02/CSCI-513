"""Integration checks for map preservation, plant isolation, and point-cloud tools."""
from pathlib import Path
import tempfile
import unittest

import run  # establishes the standalone source/vendor paths
import mujoco
import numpy as np

from campus import robot_visuals
from campus.cloud import crop, inspect, read_ply
from campus.scene import MAP, ROOT, SCENES, build_model_xml, definition
from campus.map_sites import site_report, roads
from campus.runner import MuJoCoExperiment
from campus.validation import check_routes
from coord_core.config import load_params


def experiment(scene='intersection', **kwargs):
    scenario, extra = definition(scene)
    params = load_params(ROOT / 'config/params.yaml',
                         overrides={'cbf.backend': kwargs.pop('backend', 'legacy')})
    return MuJoCoExperiment(scenario, extra, params, seed=3, visual_model='primitive', **kwargs)


class CampusTests(unittest.TestCase):
    def test_import_preserves_supplied_static_geometry(self):
        source = mujoco.MjModel.from_xml_path(str(MAP / 'usc_map.xml'))
        composed = mujoco.MjModel.from_xml_string(build_model_xml())
        self.assertEqual(source.ngeom, composed.ngeom)
        self.assertEqual(source.nbody, composed.nbody)
        for field in ('geom_pos', 'geom_quat', 'geom_size', 'geom_rgba', 'geom_contype',
                      'geom_conaffinity', 'body_pos', 'body_quat'):
            np.testing.assert_allclose(getattr(source, field), getattr(composed, field), atol=1e-12)

    def test_overlay_is_visual_and_does_not_change_trajectories(self):
        plain, overlay = experiment(), experiment(pointcloud=True)
        self.assertEqual(overlay.model.ngeom - plain.model.ngeom, 8)
        for name in ('pc_h00', 'pc_h03', 'pc_h06', 'pc_h10', 'pc_h15', 'pc_h20', 'pc_h30', 'pc_h45'):
            geom = overlay.model.geom(name)
            self.assertEqual(int(geom.contype[0]), 0)
            self.assertEqual(int(geom.conaffinity[0]), 0)
        plain.run(duration=1.)
        overlay.run(duration=1.)
        np.testing.assert_array_equal(plain.data.qpos, overlay.data.qpos)
        self.assertEqual(plain.rows, overlay.rows)

    def test_every_lane_is_free_of_sampled_static_contacts(self):
        for scene in SCENES:
            report = check_routes(scene)
            self.assertTrue(report['pass'], report)

    def test_merge_routes_cross_one_region_and_have_separated_parking_goals(self):
        exp = experiment('merge')
        region, = exp.scenario.regions
        goals = []
        for car in exp.scenario.cars:
            path = exp.scenario.paths[car.path]
            self.assertTrue(region.crosses(car.path))
            self.assertLess(car.s0, region.s_stop(car.path) - exp.params.lock.approach_horizon)
            self.assertGreater(path.length, region.s_exit(car.path) + exp.params.vehicle.radius)
            goals.append(np.asarray(path.pos(path.length)))
        for i in range(3):
            for j in range(i):
                self.assertGreater(np.linalg.norm(goals[i] - goals[j]),
                                   2 * exp.params.vehicle.radius + exp.params.cbf.d_min)
        summary = exp.run(duration=.6)
        self.assertTrue(summary['finite_state'])
        self.assertEqual(summary['artificial_fixture_count'], 0)
        self.assertFalse(summary['pass'])

    def test_active_demos_have_source_lineage_and_reject_artificial_fixtures(self):
        for name in SCENES:
            scenario, extra = definition(name)
            self.assertFalse(extra.get('fixtures'))
            self.assertGreater(len(extra['map_site']['source_roads']), 0)
            for road in extra['map_site']['source_roads']:
                self.assertEqual(roads()[road['index']], road)
        scenario, extra = definition('merge')
        extra['fixtures'] = [{'name': 'invented_wall'}]
        with self.assertRaisesRegex(ValueError, 'existing map geometry'):
            build_model_xml(scenario, extra, load_params(ROOT / 'config/params.yaml'))
        self.assertNotIn('corridor', SCENES)
        self.assertIn('not verified', site_report('corridor_candidate')['status'])

    def test_existing_map_tree_is_physically_collidable(self):
        exp = experiment('merge')
        tree = next(g for g in range(exp.model.ngeom) if exp.model.geom(g).name.endswith('_trunk'))
        exp.data.qpos[exp.qpos[0][:2]] = exp.data.geom_xpos[tree][:2]
        mujoco.mj_forward(exp.model, exp.data)
        exp.record_physics()
        summary = exp.summary()
        self.assertGreater(summary['physical_contact_steps'], 0)
        self.assertFalse(summary['safety_pass'])

    def test_departing_mapped_surface_fails_even_without_physical_contact(self):
        exp = experiment()
        exp.data.qpos[exp.qpos[0][:2]] = [10000., 10000.]
        mujoco.mj_forward(exp.model, exp.data)
        exp.record_physics()
        summary = exp.summary()
        self.assertEqual(summary['physical_contact_steps'], 0)
        self.assertFalse(summary['mapped_surface_pass'])
        self.assertFalse(summary['safety_pass'])

    def test_message_loss_does_not_leak_world_state(self):
        exp = experiment(loss='bernoulli:1')
        summary = exp.run(duration=.6)
        self.assertEqual(summary['messages']['delivered'], 0)
        for runner in exp.runners.values():
            self.assertEqual(runner.agent.peers.ids(), [])
        self.assertFalse(summary['pass'])

    def test_delayed_requests_follow_discovery_and_exercise_delay_window(self):
        exp = experiment('delay_window', delay='const:.15')
        summary = exp.run(duration=8.)
        self.assertTrue(summary['peer_discovery_pass'])
        self.assertTrue(summary['case_exercised'], summary['first_request_times'])
        self.assertEqual(len(summary['first_request_times']), 3)
        self.assertFalse(summary['pass'])

    def test_hard_brake_starts_with_motion_then_all_three_settle(self):
        exp = experiment('hard_brake', backend='lane_qp', pointcloud=True)
        summary = exp.run()
        self.assertGreater(summary['leader_speed_at_brake_mps'], .1)
        self.assertGreaterEqual(summary['settled_seconds'], 1.)
        self.assertTrue(summary['objective_pass'])
        self.assertTrue(summary['safety_pass'])
        self.assertTrue(summary['pass'])
        self.assertEqual(summary['physical_contact_steps'], 0)
        for runner in exp.runners.values():
            self.assertEqual(len(runner.agent.peers.ids()), 2)
        self.assertTrue(any(row['test_brake_override'] for row in exp.rows))
        self.assertTrue(all(row['car_id'] == 0 for row in exp.rows if row['test_brake_override']))
        self.assertFalse(any(row['test_brake_override'] for row in exp.rows if row['time_s'] < 8.))

    def test_robot_footprints_cover_their_source_meshes(self):
        params = load_params(ROOT / 'config/params.yaml')
        for name in robot_visuals.catalog()['robots']:
            # JetAcker visuals reach 0.2008 m against the team's 0.20 m radius.
            tolerance = 1e-3 if name == 'jetacker' else 0.
            self.assertGreaterEqual(robot_visuals.radius(name, params) + tolerance,
                                    robot_visuals.mesh_extent(name), name)

    def test_mixed_fleet_runs_distinct_geometry_on_the_same_controller(self):
        scenario, extra = definition('hard_brake')
        params = load_params(ROOT / 'config/params.yaml')
        model = mujoco.MjModel.from_xml_string(build_model_xml(scenario, extra, params, fleet='mixed'))
        for cid, prefix in enumerate(('shaili', 'turtlebot3_waffle_pi', 'limo_acker')):
            self.assertGreaterEqual(model.geom(f'car{cid}_{prefix}_base_link_0').id, 0)
        self.assertEqual(model.geom('car2_limo_acker_laser_link_0').type, mujoco.mjtGeom.mjGEOM_CYLINDER)
        exp = experiment('hard_brake', backend='lane_qp', fleet='mixed')
        radii = {0: .20, 1: .22, 2: .19}
        for cid, radius in radii.items():
            self.assertAlmostEqual(float(exp.model.geom(f'car{cid}_collision').size[0]), radius)
            self.assertAlmostEqual(exp.runners[cid].agent.radius, radius)
        self.assertEqual({type(r.agent) for r in exp.runners.values()}, {type(exp.runners[0].agent)})
        summary = exp.run()
        self.assertTrue(summary['pass'], summary)
        self.assertEqual(summary['physical_contact_steps'], 0)
        for cid, runner in exp.runners.items():
            views = runner.agent.peers.views(exp.data.time, exp.params)
            self.assertEqual({v.car_id: v.radius for v in views},
                             {k: r for k, r in radii.items() if k != cid})

    def test_short_braking_run_does_not_count_as_completed_event(self):
        exp = experiment('hard_brake')
        summary = exp.run(duration=7.9)
        self.assertIsNone(summary['leader_speed_at_brake_mps'])
        self.assertFalse(summary['objective_pass'])
        self.assertFalse(summary['pass'])

    def test_cloud_header_counts_and_crop_preserve_properties(self):
        report = inspect()
        self.assertEqual(report['ply']['points'], 2600180)
        self.assertEqual(report['laz']['points'], 9916053)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'crop.ply'
            report = crop((-222, -149, -191, -118), output)
            pc = read_ply(output)
            self.assertEqual(report['points'], len(pc))
            self.assertGreater(len(pc), 0)
            self.assertTrue(np.all((pc['x'] >= -222) & (pc['x'] <= -191)))
            self.assertTrue(np.all((pc['y'] >= -149) & (pc['y'] <= -118)))
            with self.assertRaises(ValueError):
                crop((0, 0, -1, 1), output)

    def test_all_assets_and_imports_resolve_inside_standalone_folder(self):
        import coord_core.agent
        import coord_ros.bridge
        import fastsim.channel
        for module in (coord_core.agent, coord_ros.bridge, fastsim.channel):
            self.assertTrue(Path(module.__file__).resolve().is_relative_to(ROOT))
        scenario, extra = definition('intersection')
        xml = build_model_xml(scenario, extra, load_params(ROOT / 'config/params.yaml'), pointcloud=True)
        self.assertNotIn('/Downloads/', xml)
        self.assertNotIn('/mujoco_experiments/', xml)
        model = mujoco.MjModel.from_xml_string(xml)
        self.assertEqual(model.nq, 9)
        for cid in range(3):
            self.assertGreaterEqual(model.geom(f'car{cid}_shaili_base_link_0').id, 0)


if __name__ == '__main__':
    unittest.main()
