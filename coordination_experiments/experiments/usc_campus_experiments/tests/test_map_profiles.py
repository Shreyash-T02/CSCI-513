"""Check coordinate transforms without changing vehicle or safety dimensions."""
import tempfile
from pathlib import Path
import unittest

import run  # establish isolated imports
import mujoco
import numpy as np

from campus.cloud import crop, read_ply
from campus.map_profiles import directory, model_scale
from campus.map_sites import roads, site_report
from campus.scene import ROOT, build_model_xml, definition
from campus.runner import MuJoCoExperiment
from campus.validation import check_routes
from coord_core.config import load_params


class MapProfileTests(unittest.TestCase):
    def test_supplied_scaled_geometry_and_radians_are_preserved(self):
        source = mujoco.MjModel.from_xml_path(str(directory('scaled') / 'usc_map_1to10.xml'))
        composed = mujoco.MjModel.from_xml_string(build_model_xml(map_profile='scaled'))
        self.assertEqual(model_scale(composed), .1)
        self.assertEqual(source.ngeom, composed.ngeom)
        for field in ('geom_pos', 'geom_quat', 'geom_size', 'body_pos', 'body_quat',
                      'mesh_vert', 'geom_contype', 'geom_conaffinity'):
            np.testing.assert_allclose(getattr(source, field), getattr(composed, field), atol=1e-12)

    def test_scale_is_applied_once_to_road_and_site_coordinates(self):
        full, scaled = roads(), roads('scaled')
        np.testing.assert_allclose(scaled[36]['points'], np.array(full[36]['points']) * .1)
        self.assertEqual(scaled[36]['model_width_m'], .5)
        a, b = site_report('intersection'), site_report('intersection', 'scaled')
        np.testing.assert_allclose(b['center'], np.array(a['center']) * .1)
        self.assertEqual(b['extent'], a['extent'] * .1)

    def test_scaled_braking_route_fits_without_shrinking_cars(self):
        self.assertTrue(check_routes('hard_brake', map_profile='scaled')['pass'])
        scenario, extra = definition('hard_brake', 'scaled')
        params = load_params(ROOT / 'config/params.yaml')
        world = MuJoCoExperiment(scenario, extra, params, map_profile='scaled', visual_model='primitive')
        self.assertEqual(float(world.model.geom('car0_collision').size[0]), params.vehicle.radius)
        self.assertAlmostEqual(float(world.model.body('car0').mass[0]), 6.)
        self.assertGreater(scenario.paths[0].length, 19.99)
        summary = world.run(duration=.6)
        self.assertEqual(summary['map_scale'], .1)
        self.assertEqual(summary['physical_contact_steps'], 0)

    def test_unreviewed_scaled_routes_fail_explicitly(self):
        for name in ('intersection', 'delay_window', 'merge'):
            with self.assertRaisesRegex(ValueError, 'no validated 1:10 route'):
                definition(name, 'scaled')

    def test_cloud_crop_transforms_xyz_and_preserves_other_properties(self):
        bounds = (-211., -136., -201., -126.)
        with tempfile.TemporaryDirectory() as temp:
            a, b = Path(temp) / 'full.ply', Path(temp) / 'scaled.ply'
            crop(bounds, a)
            crop(np.array(bounds) * .1, b, scale=.1)
            full, scaled = read_ply(a), read_ply(b)
            self.assertGreater(len(full), 0)
            self.assertEqual(len(full), len(scaled))
            for name in full.dtype.names:
                if name in ('x', 'y', 'z'):
                    np.testing.assert_allclose(scaled[name], full[name] * .1)
                else:
                    np.testing.assert_array_equal(scaled[name], full[name])

    def test_cloud_overlay_has_scaled_vertices_and_no_physical_contacts(self):
        full = mujoco.MjModel.from_xml_string(build_model_xml(pointcloud=True))
        scaled = mujoco.MjModel.from_xml_string(build_model_xml(pointcloud=True, map_profile='scaled'))
        for name in ('pc_h00', 'pc_h03', 'pc_h06', 'pc_h10', 'pc_h15', 'pc_h20', 'pc_h30', 'pc_h45'):
            a, b = full.geom(name), scaled.geom(name)
            self.assertEqual(int(b.contype[0]), 0)
            self.assertEqual(int(b.conaffinity[0]), 0)
            ai, bi = int(a.dataid[0]), int(b.dataid[0])
            av = full.mesh_vert[full.mesh_vertadr[ai]:full.mesh_vertadr[ai]+full.mesh_vertnum[ai]]
            bv = scaled.mesh_vert[scaled.mesh_vertadr[bi]:scaled.mesh_vertadr[bi]+scaled.mesh_vertnum[bi]]
            np.testing.assert_allclose(bv, av * .1, atol=2e-5)
