"""Display readouts, event handling and deterministic controller/plant isolation."""
from contextlib import nullcontext
from types import SimpleNamespace
import unittest

import mujoco
import numpy as np

from test_campus import experiment
from campus.presentation import Presentation, camera_for, dashboard, status_rows


class PresentationTests(unittest.TestCase):
    def test_annotations_and_dashboard_leave_trajectories_and_model_identical(self):
        plain, observed = experiment('merge', pointcloud=True), experiment('merge', pointcloud=True)
        presenter = Presentation(observed)
        scene = mujoco.MjvScene(observed.model, maxgeom=22000)
        camera = camera_for(observed.model, observed)
        options = mujoco.MjvOption()
        presenter.configure(camera, options)
        def observe(world):
            if int(round(world.data.time/.005)) % 20 == 0:
                mujoco.mjv_updateScene(world.model, world.data, options, None, camera,
                                      mujoco.mjtCatBit.mjCAT_ALL, scene)
                presenter.decorate(scene)
                dashboard(world)
        initial = plain.data.qpos.copy()
        plain.run(duration=3.)
        observed.run(duration=3., on_step=observe)
        self.assertGreater(np.linalg.norm(plain.data.qpos-initial), .1)
        np.testing.assert_array_equal(plain.data.qpos, observed.data.qpos)
        np.testing.assert_array_equal(plain.data.qvel, observed.data.qvel)
        self.assertEqual(plain.rows, observed.rows)
        for field in ('geom_pos', 'geom_quat', 'geom_rgba', 'geom_size', 'geom_contype',
                      'geom_conaffinity', 'body_mass', 'body_inertia'):
            np.testing.assert_array_equal(getattr(plain.model, field), getattr(observed.model, field))
        labels = {scene.geoms[i].label for i in range(scene.ngeom)
                  if scene.geoms[i].type == mujoco.mjtGeom.mjGEOM_LABEL}
        self.assertTrue({'CAR 0', 'CAR 1', 'CAR 2', 'GOAL 0', 'GOAL 1', 'GOAL 2'} <= labels)

    def test_status_readout_preserves_unsampled_and_infeasible_states(self):
        world = experiment()
        self.assertTrue(all(row['cbf'] == 'NOT SAMPLED' for row in status_rows(world)))
        world.diags[0] = {'cbf': 'INFEASIBLE_FALLBACK',
                          'lock': {'regions': {0: {'state': 'WAITING_ACKS'}}}}
        row = status_rows(world)[0]
        self.assertEqual(row['cbf'], 'INFEASIBLE_FALLBACK')
        self.assertEqual(row['lock'], 'WAITING_ACKS')
        self.assertEqual(dashboard(world).size, (360, 720))

    def test_cameras_and_key_events_do_not_advance_the_simulation(self):
        world = experiment('merge', pointcloud=True)
        presenter = Presentation(world)
        self.assertEqual(camera_for(world.model, world).elevation, -89.)
        for key in (296, 296, 32):
            presenter.key_callback(key)
        presenter.process_events()
        self.assertEqual(presenter.camera, 'follow1')
        self.assertTrue(presenter.paused)
        frame = SimpleNamespace(cam=mujoco.MjvCamera(), opt=mujoco.MjvOption(),
                                viewport=mujoco.MjrRect(0, 0, 1400, 720),
                                user_scn=mujoco.MjvScene(world.model, maxgeom=512),
                                lock=nullcontext)
        images = []
        frame.set_images = images.append
        frame.clear_images = images.clear
        state = world.data.qpos.copy()
        presenter.update_viewer(frame)
        self.assertEqual(images[-1][1].shape, (720, 360, 3))
        self.assertGreater(frame.user_scn.ngeom, 0)
        presenter.key_callback(297)  # hide annotations
        presenter.key_callback(298)  # hide cloud
        presenter.update_viewer(frame)
        self.assertEqual(frame.user_scn.ngeom, 0)
        self.assertFalse(frame.opt.geomgroup[1])
        np.testing.assert_array_equal(state, world.data.qpos)
        self.assertEqual(world.data.time, 0.)


if __name__ == '__main__':
    unittest.main()
