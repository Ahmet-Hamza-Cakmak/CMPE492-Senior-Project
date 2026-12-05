"""Known contact episodes, timing, geometry arrival, telemetry, transport."""
import unittest
from dataclasses import FrozenInstanceError
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import mujoco
from navprobe.monitoring import RuntimeMonitor
from navprobe import open_simulation


class MonitoringTests(unittest.TestCase):
    def model(self):
        model=mujoco.MjModel.from_xml_string('''<mujoco><option gravity="0 0 0"/><worldbody>
        <geom name="ground" type="plane" size="10 10 .1"/>
        <geom name="wall" type="box" pos="1 0 .5" size=".1 2 .5"/>
        <body name="robot" pos="0 0 .5"><freejoint/><geom type="sphere" size=".2" mass="1"/></body>
        </worldbody></mujoco>''')
        data=mujoco.MjData(model);mujoco.mj_forward(model,data)
        return model,data

    def test_collision_episodes_floor_exclusion_and_reset(self):
        model,data=self.model();monitor=RuntimeMonitor(model);monitor.reset(data)
        def at(x,z=.5):
            data.qpos[0]=x;data.qpos[2]=z;data.time+=.01
            mujoco.mj_forward(model,data)
            return monitor.update(data)
        self.assertEqual(at(0).collision_count,0)
        self.assertEqual(at(.8).collision_count,1)
        self.assertEqual(at(.8).collision_count,1)
        self.assertEqual(at(0).collision_count,1)
        self.assertEqual(at(.8).collision_count,2)
        self.assertEqual(at(0,.15).collision_count,2)
        monitor.reset(data);self.assertEqual(monitor.snapshot.collision_count,0)

    def test_goal_time_speed_acceleration_and_reset(self):
        model,data=self.model()
        scenario=SimpleNamespace(closed=False)
        with patch('navprobe.scenarios.spatial.placement_geometry',return_value=SimpleNamespace(anchors=((0,0),(2,0)))):
            monitor=RuntimeMonitor(model,scenario)
        monitor.reset(data)
        data.qpos[0]=2;data.qvel[0]=1;data.time=1
        mujoco.mj_forward(model,data)
        snapshot=monitor.update(data)
        self.assertTrue(snapshot.goal_reached);self.assertEqual(snapshot.time_to_goal,1)
        self.assertFalse(snapshot.collided)
        self.assertAlmostEqual(snapshot.robot.speed,1)
        self.assertAlmostEqual(snapshot.robot.acceleration,1)
        with self.assertRaises(FrozenInstanceError):snapshot.elapsed_time=10
        data.time=61;mujoco.mj_forward(model,data)
        self.assertEqual(monitor.update(data).status,'running')
        self.assertEqual(monitor.snapshot.time_to_goal,1)
        data.time=0;monitor.update(data)
        self.assertEqual(monitor.snapshot.elapsed_time,0)
        self.assertEqual(RuntimeMonitor(model).reset(data).goal_reached,None)

    def test_library_continues_past_sixty_seconds_and_retains_results(self):
        with open_simulation(robot='simple_robot',corridor=((4,0),),width=2,
                             auto_follow=False) as session:
            session.data.time=61
            session.step(10)
            self.assertFalse(session.finished)
            self.assertEqual(session.results.status,'running')
            self.assertFalse(session.results.goal_reached)
            self.assertIsNone(session.results.time_to_goal)
            self.assertGreater(session.results.elapsed_time,61)
            session.reset();self.assertFalse(session.finished)
        self.assertEqual(session.results.status,'closed')

    def test_execution_has_no_time_limit_option(self):
        from navprobe import prepare_run,RunOptions
        request=prepare_run(robot='simple_robot')
        self.assertNotIn('--time-limit',request.worker_request()[0])
        self.assertNotIn('time_limit',RunOptions.__dataclass_fields__)

    def test_viewer_overlay_callback_and_user_close(self):
        from navprobe.simulation import run
        model,data=self.model()
        class Viewer:
            def __init__(self):
                self.cam=mujoco.MjvCamera()
                self.texts=[]
            def __enter__(self):return self
            def __exit__(self,*exc):pass
            def is_running(self):
                self.iterations=getattr(self,"iterations",0)+1
                return self.iterations<=5
            def set_texts(self,text):self.texts.append(text)
            def sync(self):pass
        viewer=Viewer();reports=[]
        with patch('mujoco.viewer.launch_passive',return_value=viewer),patch('navprobe.simulation.time.sleep'):
            result=run(model,monitoring_callback=reports.append)
        self.assertEqual(result.status,'closed')
        self.assertEqual(reports[-1],result)
        self.assertTrue(viewer.texts)
        self.assertIn('collisions',viewer.texts[0][3])
        self.assertIsNotNone(result.robot)

    def test_gui_live_transport_without_time_limit(self):
        import json,tempfile
        from PySide6.QtWidgets import QApplication
        from navprobe.ui.editor import ScenarioWindow
        app=QApplication.instance() or QApplication([])
        with tempfile.TemporaryDirectory() as directory:
            window=ScenarioWindow(directory)
            model,data=self.model();snapshot=RuntimeMonitor(model).reset(data)
            payload=('NAVPROBE_MONITOR '+json.dumps(snapshot.to_dict())+'\n').encode()
            try:
                with patch.object(window.process,'readAllStandardOutput',side_effect=[payload[:20],payload[20:]]):
                    window._read_monitoring()
                    window._read_monitoring()
                self.assertIn('speed',window.telemetry.text())
                self.assertIn('collisions 0',window.telemetry.text())
                self.assertFalse(hasattr(window,'time_limit'))
            finally:
                window.dirty=False;window.close();window.deleteLater();app.processEvents()

    def test_dynamic_strikes_actual_robot_twice_without_protective_bounce(self):
        import math
        from navprobe import Scenario,Corridor,DynamicObstacle,DynamicObstacleSettings
        from navprobe.simulation.dynamic import DynamicWorld
        for controller in ('bounce','go-stop'):
            with self.subTest(controller=controller):
                model=mujoco.MjModel.from_xml_string('''<mujoco><option timestep=".002" gravity="0 0 0"/>
                <worldbody><body name="robot" pos="0 0 .2"><joint type="hinge" axis="0 0 1"/>
                <geom type="sphere" size=".2" mass="1"/>
                <geom type="sphere" pos="0 0 1.5" size=".05" mass=".1"/>
                </body><body name="dynamic_obstacle_0" mocap="true" pos="2 0 .2">
                <geom name="dynamic_obstacle_geom_0" type="cylinder" size=".2 .2"/>
                </body></worldbody></mujoco>''')
                data=mujoco.MjData(model);mujoco.mj_forward(model,data)
                settings=DynamicObstacleSettings(count=1,controller=controller,radius=.2,height=.4,
                    speed=1,max_speed=1,angle_jitter=0,speed_jitter=0,go_min=100,go_max=100)
                scenario=Scenario((Corridor(6),),width=3,dynamics=settings,
                    dynamic_objects=(DynamicObstacle(2,0,.2,.4,math.pi,1,controller),))
                world=DynamicWorld(model,scenario);world.reset(data)
                monitor=RuntimeMonitor(model,scenario);monitor.reset(data,world.view.observation)
                for impact in (1,2):
                    if impact==2:
                        data.mocap_pos[0]=[2,0,.2]
                        world.velocities[0]=np.array([-1.,0.])
                        if controller=='go-stop':world.motion[0].travel_velocity=np.array([-1.,0.])
                        mujoco.mj_forward(model,data)
                        monitor.update(data,world.view.observation)
                    hit_position=None
                    for _ in range(1200):
                        world.advance(data);mujoco.mj_step(model,data);world.publish(data,refresh=True)
                        snapshot=monitor.update(data,world.view.observation)
                        if snapshot.collision_count==impact and hit_position is None:
                            hit_position=float(data.mocap_pos[0,0])
                        if hit_position is not None and data.mocap_pos[0,0]>.6:
                            break
                    self.assertIsNotNone(hit_position)
                    self.assertLess(hit_position,.41)
                    self.assertEqual(snapshot.collision_count,impact)
                    self.assertGreater(world.velocities[0][0],0)

    def test_gui_distinguishes_normal_exit_from_crash_and_labels_stderr(self):
        import tempfile
        from PySide6.QtWidgets import QApplication,QMessageBox
        from PySide6.QtCore import QProcess
        from navprobe.ui.editor import ScenarioWindow
        app=QApplication.instance() or QApplication([])
        with tempfile.TemporaryDirectory() as folder:
            window=ScenarioWindow(folder)
            try:
                window.stopping=False
                window.last_error_output="Failed to load plugin 'libdecor-gtk.so': failed to init\nNo plugins found, falling back on no decorations"
                with patch.object(window,'_read_errors'),patch.object(window,'_read_monitoring'),patch.object(QMessageBox,'warning') as warning:
                    window._simulation_finished(0,QProcess.ExitStatus.NormalExit)
                    warning.assert_not_called()
                    window._simulation_finished(139,QProcess.ExitStatus.CrashExit)
                    text=warning.call_args.args[2]
                    self.assertIn('exit code 139',text)
                    self.assertIn('crashed',text)
                    self.assertIn('do not identify the cause',text)
                    warning.reset_mock()
                    window._simulation_finished(0,QProcess.ExitStatus.CrashExit)
                    warning.assert_called_once()
            finally:
                window.dirty=False;window.close();window.deleteLater();app.processEvents()
