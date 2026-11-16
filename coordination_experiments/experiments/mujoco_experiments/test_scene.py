"""MuJoCo model, geometry import and real collision checks; no ROS required."""
import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from import_scene import build_scene, read_geometry, read_pcd

ROOT = Path(__file__).parent


class SceneTests(unittest.TestCase):
    def test_prototype_supports_planar_motion(self):
        model = mujoco.MjModel.from_xml_path(str(ROOT / 'scenes/courtyard_prototype.xml'))
        data = mujoco.MjData(model)
        data.ctrl[:2] = [.2, .1]
        for _ in range(200):
            mujoco.mj_step(model, data)
        self.assertGreater(data.qpos[0], .1)
        self.assertGreater(data.qpos[1], .05)
        self.assertTrue(np.isfinite(data.qpos).all())

    def test_imported_obstacle_stops_a_moving_body(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'scene.xml'
            build_scene([[.9, 0, .3]], None, path, voxel=.25)
            root = ET.parse(path)
            body = ET.SubElement(root.find('worldbody'), 'body', pos='0 .1 .3')
            ET.SubElement(body, 'joint', name='motion', type='slide', axis='1 0 0')
            ET.SubElement(body, 'geom', type='box', size='.1 .1 .1', mass='1')
            actuator = ET.SubElement(root.getroot(), 'actuator')
            ET.SubElement(actuator, 'velocity', joint='motion', kv='30', ctrlrange='0 .5', forcerange='-2 2')
            root.write(path)
            model = mujoco.MjModel.from_xml_path(str(path))
            data = mujoco.MjData(model)
            data.ctrl[0] = .5
            contacts = 0
            for _ in range(600):
                mujoco.mj_step(model, data)
                contacts = max(contacts, data.ncon)
            self.assertGreater(contacts, 0)
            self.assertLess(data.qpos[0], .68)

    def test_crop_and_origin_reject_nonfinite_and_outside_geometry(self):
        with tempfile.TemporaryDirectory() as directory:
            info = build_scene([[100., 200., 1.], [100.1, 200., 1.], [200., 200., 1.], [np.nan, 1., 1.]],
                               None, Path(directory) / 'map.xml', origin=(100, 200, 0), crop=(-1, 1, -1, 1))
            self.assertEqual(info['retained_points'], 2)
            model = mujoco.MjModel.from_xml_path(str(Path(directory) / 'map.xml'))
            self.assertTrue(np.isfinite(model.geom_pos).all())

    def test_ascii_and_binary_pcd_have_matching_coordinates(self):
        with tempfile.TemporaryDirectory() as directory:
            points = np.array([[.1, .2, .3], [1., 2., 3.]], dtype='<f4')
            header = b'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\n'
            for mode in ['ascii', 'binary']:
                path = Path(directory) / (mode + '.pcd')
                payload = b'.1 .2 .3\n1 2 3\n' if mode == 'ascii' else points.tobytes()
                path.write_bytes(header + b'DATA ' + mode.encode() + b'\n' + payload)
                loaded, _ = read_pcd(path)
                np.testing.assert_allclose(loaded, points)

    def test_mesh_faces_are_sampled_not_just_vertices(self):
        import trimesh
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'box.obj'
            trimesh.creation.box().export(path)
            points, colors = read_geometry(path)
            self.assertEqual(points.shape, (100_000, 3))
            self.assertEqual(colors.shape, points.shape)
            self.assertTrue(np.isfinite(points).all())

    def test_empty_or_oversized_import_fails_explicitly(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'scene.xml'
            with self.assertRaisesRegex(ValueError, 'No finite points'):
                build_scene([[100., 100., 1.]], None, path)
            with self.assertRaisesRegex(ValueError, 'exceed limit'):
                build_scene([[0, 0, 1.], [1., 0, 1.]], None, path, max_voxels=1)


if __name__ == '__main__':
    unittest.main()
