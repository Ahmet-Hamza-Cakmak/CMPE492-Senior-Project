"""Predictive example registration, sensed motion, geometry and reset."""
import unittest
import numpy as np
from navprobe import example_robot, load_config, open_simulation, prepare_run
from navprobe.assets import controller_mode
from navprobe.assets.tiago_predictive_robot.obstacle_tracker import ObstacleTracker


class PredictiveTiagoTests(unittest.TestCase):
    def test_config_modes_and_original_are_distinct(self):
        request = prepare_run(load_config('examples/tiago-predictive.toml'))
        self.assertEqual(request.robot_path, example_robot('tiago_predictive_robot'))
        self.assertNotEqual(request.robot_path, example_robot('tiago_robot'))
        self.assertEqual(controller_mode(request.robot_path, request.scenario), 'dwa')
        with self.assertRaises(ValueError):
            prepare_run(robot='tiago_predictive_robot', terrain='waves')

    def test_sensor_tracker_estimates_motion_without_world_state(self):
        tracker = ObstacleTracker(np.empty((0, 2)), 1.)
        tracker.update(0., np.array([[2., 0.]]))
        tracked = tracker.update(.1, np.array([[2.05, 0.]]))
        self.assertGreater(tracked[0][1][0], 0.)
        np.testing.assert_allclose(tracked[0][0], [2.05, 0.])

    def test_geometry_forecast_and_physical_progress_reset(self):
        with open_simulation(robot='tiago_predictive_robot', corridor=((3, 0),), width=2) as session:
            follower = session.controller.follower
            obstacle = (np.array([2., 0.]), np.array([0., .5]), .3)
            forecast = follower.dwa.obstacle_positions(obstacle, np.array([0., 1.]), np.empty((0, 2)), 1.)
            np.testing.assert_allclose(forecast, [[2., 0.], [2., .5]])
            outside = np.array([[1., 2., 0.]])
            self.assertLess(follower.dwa.minimum_clearance(outside, np.empty((0, 2)), np.empty((0, 2)), 1.), 0.)
            session.step(1000)
            self.assertGreater(session.data.xpos[follower.body, 0], .1)
            self.assertEqual(follower.last_tracks, [])  # mapped walls are filtered
            session.reset()
            follower = session.controller.follower
            self.assertEqual(follower.last_tracks, [])
            self.assertEqual(follower.tracker.tracks, [])
            self.assertEqual(follower.command, (0., 0.))

    def test_gui_loads_predictive_example(self):
        from PySide6.QtWidgets import QApplication
        from navprobe.ui.editor import ScenarioWindow
        import tempfile
        app = QApplication.instance() or QApplication([])
        with tempfile.TemporaryDirectory() as directory:
            window = ScenarioWindow(directory)
            try:
                window.apply_config('examples/tiago-predictive.toml')
                self.assertEqual(window.robot_path.text(), str(example_robot('tiago_predictive_robot')))
                self.assertIn('TIAGo', window.robot_choice.currentText())
            finally:
                window.dirty = False
                window.close()
                window.deleteLater()
                app.processEvents()
