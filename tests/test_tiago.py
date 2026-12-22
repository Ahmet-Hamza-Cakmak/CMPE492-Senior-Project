"""Installed sensor robot, shared interfaces, sensing, and physical navigation."""
from contextlib import redirect_stdout, redirect_stderr
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

from navprobe import (Corridor, Scenario, MazeScenario, LoopScenario, Terrain,
                      StaticObjectSettings, StaticBox, example_robot, load_config,
                      open_simulation, prepare_run)
from navprobe.assets import controller_mode, EXAMPLES
from navprobe import cli


class TiagoTests(unittest.TestCase):
    def test_model_assets_sensors_footprint_and_modes(self):
        path = example_robot('tiago_robot')
        self.assertTrue((path.parent/'LICENSE').is_file())
        model = mujoco.MjModel.from_xml_path(str(path))
        self.assertEqual(model.nsensor, 25)
        self.assertEqual(model.nu, 2)
        for name in ('laser00','laser09','laser18','sonar_left','sonar_back','sonar_right','imu_accel','imu_gyro','imu_quat'):
            self.assertGreaterEqual(model.sensor(name).id,0)
        request = prepare_run(robot='tiago_robot',corridor=((3,0),),width=2)
        self.assertGreater(request.footprint.radius,.4)
        self.assertEqual(controller_mode(path,request.scenario),'dwa')
        for mode in ('line','astar'):
            with self.assertRaises(ValueError):
                prepare_run(robot='tiago_robot',corridor=((3,0),),width=2,navigation=mode)
        with self.assertRaises(ValueError):
            prepare_run(robot='tiago_robot',corridor=((3,0),),width=2,terrain='waves')
        with self.assertRaises(ValueError):
            prepare_run(robot='simple_robot',navigation='dwa')
        self.assertFalse(prepare_run(robot='tiago_robot',auto_follow=False,terrain='waves',width=2).automatic)
        with self.assertRaises(ValueError):
            with open_simulation(robot='tiago_robot',corridor=((3,0),),width=2,navigation_clearance=.25):
                pass

    def test_range_hits_are_live_and_controller_reset_clears_state(self):
        scenario = Scenario((Corridor(6),),width=3,
            objects=StaticObjectSettings(count=1),static_objects=(StaticBox(3,0,.5,.5,.4),))
        with open_simulation(robot='tiago_robot',scenario=scenario) as session:
            follower = session.controller.follower
            points = follower.read_obstacle_points(session.data)
            self.assertTrue(np.any((np.abs(points[:,0]-2.75)<.02)&(np.abs(points[:,1])<.1)))
            initial_range = float(session.data.sensor('laser09').data[0])
            session.step(1000)
            self.assertNotAlmostEqual(float(session.data.sensor('laser09').data[0]),initial_range, places=2)
            self.assertGreater(len(follower.last_obstacle_points),0)
            self.assertGreater(session.data.xpos[follower.body,0],.2)
            self.assertTrue(np.all(np.abs(session.data.ctrl)<=15.3))
            session.reset()
            self.assertEqual(session.controller.follower.waypoint,1)
            self.assertFalse(session.controller.follower.finished)
            self.assertEqual(session.data.time,0)

    def test_physical_navigation_finishes_and_avoids_static_geometry(self):
        cases = [Scenario((Corridor(3),),width=2),
                 Scenario((Corridor(3),Corridor(3,90)),width=2),
                 MazeScenario(rows=2,columns=2,width=2,cell_size=3),
                 Scenario((Corridor(6),),width=3,objects=StaticObjectSettings(count=1),
                          static_objects=(StaticBox(3,0,.5,.5,.4),))]
        for scenario in cases:
            with self.subTest(scenario=scenario):
                with open_simulation(robot='tiago_robot',scenario=scenario) as session:
                    follower = session.controller.follower
                    obstacles = {i for i in range(session.model.ngeom) if (session.model.geom(i).name or '').startswith(('corridor_wall','static_box'))}
                    for _ in range(20000):  # 40 simulated seconds per case
                        session.step()
                        self.assertFalse(any(any(int(g) in obstacles for g in c.geom) for c in session.data.contact))
                        if follower.finished:
                            break
                    self.assertTrue(follower.finished, (session.data.time,session.data.xpos[follower.body].copy(),follower.last_status))
                    self.assertLessEqual(np.linalg.norm(session.data.xpos[follower.body,:2]-np.array(follower.plan.points[-1])),follower.goal_tolerance+.01)
                    session.step(100)
                    self.assertTrue(np.allclose(session.data.ctrl,0))

    def test_closed_layout_repeats_and_immediate_sensor_hazard_requests_stop(self):
        with open_simulation(robot='tiago_robot',scenario=LoopScenario(radius=4,width=2)) as session:
            follower = session.controller.follower
            for _ in range(50000):
                session.step()
                if follower.laps:
                    break
            self.assertEqual(follower.laps,1)
            self.assertFalse(follower.finished)
            command = follower._select_command((0.,0.,0.),0.,0.,(2.,0.),np.array([[.1,0.]]))
            self.assertEqual(command,(0.,0.))
            self.assertEqual(follower.last_status,'no_admissible_trajectory')

    def test_toml_cli_worker_and_gui_select_the_same_robot_and_mode(self):
        text = 'version = 1\n[scenario]\ncorridor = [[3,0]]\nwidth = 2.0\n[run]\nrobot = "tiago_robot"\nnavigation = "dwa"\ngrid_resolution = 0.2\n'
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'tiago.toml';path.write_text(text)
            config = load_config(path)
            request = prepare_run(config)
            args = cli.parser().parse_args(['run','--config',str(path)])
            with redirect_stdout(io.StringIO()),redirect_stderr(io.StringIO()):
                command,payload = cli.worker_request(args)
            self.assertEqual((command,payload),request.worker_request())
            self.assertIn('dwa',command)
            from PySide6.QtWidgets import QApplication,QMessageBox
            from navprobe.ui.editor import ScenarioWindow
            app = QApplication.instance() or QApplication([])
            window = ScenarioWindow(directory)
            try:
                self.assertEqual(window.robot_choice.count(),len(EXAMPLES)+1)
                window.apply_config(path)
                self.assertEqual(window.robot_path.text(),str(example_robot('tiago_robot')))
                with patch.object(window.process,'start') as start,patch.object(QMessageBox,'warning') as warning:
                    window.launch()
                    self.assertFalse(warning.called,warning.call_args_list)
                    start.assert_called_once()
                    arguments = window.process.arguments()
                    gui_mode = arguments[arguments.index('--navigation') + 1]
                    self.assertEqual(gui_mode, 'auto')
                    self.assertEqual(controller_mode(window.robot_path.text(), window.scenario(), gui_mode),
                                     controller_mode(request.robot_path, request.scenario, request.options.navigation))
                    self.assertEqual(arguments[arguments.index('--robot') + 1], str(request.robot_path))
                    self.assertEqual(float(arguments[arguments.index('--grid-resolution') + 1]), .2)
            finally:
                window.dirty=False;window.close();window.deleteLater();app.processEvents()
