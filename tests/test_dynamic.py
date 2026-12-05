"""Scenic placement, swept bounces, seed/reset behaviour, and public observations."""
from contextlib import redirect_stdout, redirect_stderr
from dataclasses import replace
import io
import math
from pathlib import Path
import random
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from shapely.geometry import Point, box

from navprobe import (Scenario, Corridor, LoopScenario, DungeonScenario, MazeScenario,
    DynamicObstacle, DynamicObstacleSettings, StaticBox, StaticObjectSettings,
    create_scenario, dynamic_objects, open_simulation, generate_environment, prepare_run,
    SimulationObservation)
from navprobe.scenarios.dynamic import movement_region
from navprobe.scenarios.library import parse_preset
from navprobe.simulation.dynamic import reflect_velocity, BounceMotion, GoStopMotion
from navprobe import cli


class BounceTests(unittest.TestCase):
    def test_go_stop_phases_bounce_and_replay(self):
        settings=DynamicObstacleSettings(controller='go-stop',go_min=1,go_max=1,
            stop_min=.5,stop_max=.5,speed=1,max_speed=1,angle_jitter=0,speed_jitter=0)
        motion=GoStopMotion(settings,box(0,0,2,2),0)
        position,velocity=motion.advance((1.5,1),(1,0),1)
        self.assertLess(position[0],1.6)
        self.assertGreater(motion.bounces,0)
        np.testing.assert_allclose(velocity,(0,0))
        stopped=position.copy()
        position,velocity=motion.advance(position,velocity,.25)
        np.testing.assert_allclose(position,stopped)
        np.testing.assert_allclose(velocity,(0,0))
        position,velocity=motion.advance(position,velocity,.5)
        self.assertLess(position[0],stopped[0])
        self.assertLess(velocity[0],0)
        settings=replace(settings,go_min=.1,go_max=.4,stop_min=.1,stop_max=.3)
        def run(seed):
            motion=GoStopMotion(replace(settings,motion_seed=seed),box(0,0,2,2),0)
            position=np.array([1.,1.]);velocity=np.array([1.,0.]);trace=[]
            for _ in range(100):
                position,velocity=motion.advance(position,velocity,.02)
                trace.append((*position,*velocity))
            return np.array(trace)
        np.testing.assert_array_equal(run(7),run(7))
        self.assertFalse(np.array_equal(run(7),run(8)))
        for kwargs in ({'go_min':0},{'stop_min':3,'stop_max':2},{'go_max':float('nan')}):
            with self.assertRaises(ValueError):
                DynamicObstacleSettings(**kwargs)

    def test_reflection_variation_and_bounds(self):
        settings=DynamicObstacleSettings(min_speed=.1,speed=1,max_speed=3)
        rng=random.Random(3)
        speeds=[];angles=[]
        for _ in range(100):
            velocity=reflect_velocity((1,-1),(0,1),settings,rng)
            speed=np.linalg.norm(velocity)
            angle=math.acos(velocity[1]/speed)
            self.assertTrue(math.sqrt(2)*.9-1e-10<=speed<=math.sqrt(2)*1.1+1e-10)
            self.assertTrue(math.pi/4*.9-1e-10<=angle<=math.pi/4*1.1+1e-10)
            self.assertGreater(velocity[1],0)
            speeds.append(speed);angles.append(angle)
        self.assertGreater(np.std(speeds),.01);self.assertGreater(np.std(angles),.01)
        head_on=reflect_velocity((0,-1),(0,1),settings,rng)
        self.assertAlmostEqual(head_on[0],0)
        bounded=replace(settings,min_speed=.9,speed=1,max_speed=1)
        for _ in range(50):
            self.assertTrue(.9<=np.linalg.norm(reflect_velocity((0,-1),(0,1),bounded,rng))<=1+1e-10)

    def test_swept_walls_corners_and_circle_hits(self):
        settings=DynamicObstacleSettings(angle_jitter=0,speed_jitter=0,speed=1,max_speed=3)
        motion=BounceMotion(settings,box(0,0,4,4),0)
        position,velocity=motion.advance((1,2),(3,0),1.5)
        np.testing.assert_allclose(position,(2.5,2),atol=2e-6)
        np.testing.assert_allclose(velocity,(-3,0),atol=1e-8)
        # A thin internal wall must not be skipped even when a step crosses it.
        region=box(0,0,6,4).difference(box(3,-1,3.02,5))
        motion=BounceMotion(settings,region,0)
        position,_=motion.advance((2,2),(3,0),1)
        self.assertLess(position[0],3)
        motion=BounceMotion(settings,box(-3,-3,3,3),0)
        position,velocity=motion.advance((-2,0),(2,0),1,circles=[((0,0),.5)])
        self.assertLess(position[0],-.5)
        self.assertLess(velocity[0],0)
        motion=BounceMotion(DynamicObstacleSettings(),box(-2,-2,2,2),0)
        position=np.array([0.,0.]);velocity=np.array([1.,1.])*.35
        for _ in range(200):
            position,velocity=motion.advance(position,velocity,.2)
            self.assertTrue(motion.region.buffer(1e-8).covers(Point(position)))
        self.assertGreater(motion.bounces,0)


class DynamicIntegrationTests(unittest.TestCase):
    def test_dynamic_barrier_is_allowed_and_excluded_from_static_planning(self):
        from navprobe.scenarios.dynamic import validate_dynamic
        from navprobe.scenarios.population import navigation_connected
        from navprobe.navigation import plan_scenario
        settings=DynamicObstacleSettings(count=1,radius=.3,clearance=.1)
        base=Scenario((Corridor(8),),width=1.2,dynamics=settings)
        agent=DynamicObstacle(4,0,.3,.5,0,.35)
        scenario=replace(base,dynamic_objects=(agent,))
        self.assertFalse(navigation_connected(scenario,(agent,)))
        self.assertEqual(validate_dynamic(scenario,(agent,)),(agent,))
        self.assertGreater(plan_scenario(scenario).length,0)
        with patch('navprobe.scenarios.population.navigation_connected',side_effect=AssertionError('Dynamic validation must not check connectivity')):
            self.assertEqual(validate_dynamic(scenario,(agent,)),(agent,))
        invalid=replace(agent,x=0,y=2)
        with self.assertRaises(ValueError):
            validate_dynamic(scenario,(invalid,))


    def test_mixed_assignments_persistence_colors_and_runtime(self):
        options=dict(corridor=((20,0),),width=6,dynamic_objects=6,
            dynamic_controller='mixed',dynamic_seed=7,dynamic_go_min=.1,
            dynamic_go_max=.2,dynamic_stop_min=.1,dynamic_stop_max=.2)
        preset=create_scenario(**options)
        agents=preset.scenario.dynamic_objects
        self.assertEqual(len(agents),6)
        self.assertEqual({obj.controller for obj in agents},{'bounce','go-stop'})
        self.assertEqual(create_scenario(**options),preset)
        changed=create_scenario(scenario=preset,motion_seed=13)
        self.assertEqual(changed.scenario.dynamic_objects,agents)
        with patch.dict('sys.modules',{'scenic':None}):
            self.assertEqual(parse_preset(preset.to_dict()),preset)
        changed=create_scenario(scenario=preset,dynamic_controller='go-stop')
        self.assertTrue(all(obj.controller=='go-stop' for obj in changed.scenario.dynamic_objects))
        with open_simulation(scenario=preset,robot='tiago_robot',auto_follow=False) as session:
            for i,obj in enumerate(agents):
                rgba=session.model.geom(f'dynamic_obstacle_geom_{i}').rgba
                self.assertEqual(rgba[1]>rgba[0],obj.controller=='go-stop')
            initial=session.observation
            paused=set()
            for _ in range(250):
                session.step()
                for i,state in enumerate(session.observation.dynamic_obstacles):
                    if np.linalg.norm(state.velocity)==0:
                        paused.add(i)
            self.assertEqual(paused,{i for i,obj in enumerate(agents) if obj.controller=='go-stop'})
            final=session.observation
            session.reset()
            self.assertEqual(session.observation,initial)
            session.step(250)
            self.assertEqual(session.observation,final)

    def test_all_layouts_scenic_population_and_saved_reload_without_scenic(self):
        import scenic  # Initialise before checking global RNG preservation.
        before=random.getstate();numpy_before=np.random.get_state()
        layouts=(Scenario((Corridor(8),),width=3),LoopScenario(radius=6,width=3),
                 DungeonScenario(),MazeScenario(rows=3,columns=3))
        for base in layouts:
            with self.subTest(layout=type(base).__name__):
                preset=create_scenario(scenario=base,dynamic_objects=2,dynamic_seed=7)
                agents=dynamic_objects(preset.scenario)
                self.assertEqual(len(agents),2)
                self.assertEqual(create_scenario(scenario=base,dynamic_objects=2,dynamic_seed=7),preset)
                changed=create_scenario(scenario=preset,motion_seed=9,bounce_angle_jitter=.05)
                self.assertEqual(dynamic_objects(changed.scenario),agents)
                payload=preset.to_dict()
                with patch.dict('sys.modules',{'scenic':None}):
                    restored=parse_preset(payload)
                    self.assertEqual(restored,preset)
                    with tempfile.TemporaryDirectory() as directory:
                        exported=generate_environment(restored,Path(directory)/'scene.xml')
                        self.assertTrue(exported.path.is_file())
        self.assertEqual(random.getstate(),before)
        after=np.random.get_state()
        self.assertEqual(after[0],numpy_before[0]);np.testing.assert_array_equal(after[1],numpy_before[1])

    def test_current_observations_reset_and_private_policy_separation(self):
        class Controller:
            def reset(self,model,data,context):
                self.initial=context.observation
                self.seen=[]
                self.assertions=context.scenario.dynamics.count
            def step(self,model,data,context):
                observation=context.observation
                self.seen.append(observation)
                for i,agent in enumerate(observation.dynamic_obstacles):
                    np.testing.assert_allclose(agent.position,data.body(f'dynamic_obstacle_{i}').xpos)
                assert observation.time==data.time
            def close(self):pass
        controller=Controller()
        with open_simulation(robot='tiago_robot',corridor=((8,0),),width=3,
                             dynamic_objects=2,auto_follow=False,controller=controller) as session:
            initial=session.observation
            self.assertIsInstance(initial,SimulationObservation)
            self.assertEqual(controller.assertions,0)
            session.step(1000)
            last=session.observation
            self.assertEqual(len(last.dynamic_obstacles),2)
            self.assertGreater(last.time,initial.time)
            self.assertNotEqual(last.dynamic_obstacles[0].position,initial.dynamic_obstacles[0].position)
            session.reset();self.assertEqual(session.observation,initial)
            session.step(1000);self.assertEqual(session.observation,last)
            self.assertNotEqual(controller.seen[0].time,controller.seen[-1].time)

    def test_bounce_against_static_boxes_and_seeded_replay(self):
        settings=DynamicObstacleSettings(count=1,speed=.5,min_speed=.1,max_speed=.8)
        scenario=Scenario((Corridor(8),),width=4,objects=StaticObjectSettings(count=1),
            static_objects=(StaticBox(4,0,.5,.5,.4),),dynamics=settings,
            dynamic_objects=(DynamicObstacle(2,0,.25,.5,0,.5),))
        outputs=[]
        for seed in (1,1,2):
            current=replace(scenario,dynamics=replace(settings,motion_seed=seed))
            with open_simulation(robot='tiago_robot',scenario=current,auto_follow=False) as session:
                for _ in range(400):
                    session.step(10)
                    position=session.observation.dynamic_obstacles[0].position
                    self.assertTrue(movement_region(current).buffer(1e-7).covers(Point(position[:2])))
                self.assertGreater(session._world.motion[0].bounces,0)
                outputs.append(session.observation)
        self.assertEqual(outputs[0],outputs[1]);self.assertNotEqual(outputs[0],outputs[2])

    def test_viewer_and_headless_publish_identical_motion(self):
        from types import SimpleNamespace
        from unittest.mock import MagicMock
        from navprobe.simulation import build_model,run,example_robot
        from navprobe.experiments.controllers import ControllerContext
        class Controller:
            def reset(self,model,data,context):self.seen=[]
            def step(self,model,data,context):self.seen.append(context.observation)
            def close(self):pass
        settings=DynamicObstacleSettings(count=1,speed=.5)
        scenario=Scenario((Corridor(8),),width=3,dynamics=settings,
            dynamic_objects=(DynamicObstacle(3,.6,.25,.5,math.pi/2,.5),))
        headless=Controller()
        with open_simulation(robot='tiago_robot',scenario=scenario,auto_follow=False,controller=headless) as session:
            session.step(800)
        viewer_controller=Controller()
        viewer=MagicMock()
        viewer.cam=SimpleNamespace(lookat=np.zeros(3),distance=0,elevation=0)
        viewer.is_running.side_effect=[True]*800+[False]
        with patch('mujoco.viewer.launch_passive') as launch,patch('navprobe.simulation.time.sleep'):
            launch.return_value.__enter__.return_value=viewer
            run(build_model(example_robot('tiago_robot'),scenario),scenario,
                controller=viewer_controller,context=ControllerContext(Path('.'),{},scenario,None,None))
        self.assertEqual(headless.seen,viewer_controller.seen)

    def test_gui_cli_and_toml_share_frozen_agents(self):
        from PySide6.QtWidgets import QApplication,QMessageBox
        from navprobe.ui.editor import ScenarioWindow
        app=QApplication.instance() or QApplication([])
        text='version = 1\n[scenario]\ncorridor = [[8,0]]\nwidth = 3.0\ndynamic_objects = 2\ndynamic_controller = "go-stop"\ndynamic_go_min = 0.1\ndynamic_go_max = 0.2\ndynamic_stop_min = 0.1\ndynamic_stop_max = 0.2\nbounce_angle_jitter = 0.05\n[run]\nrobot = "tiago_robot"\nnavigation = "dwa"\n'
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'dynamic.toml';path.write_text(text)
            request=prepare_run(path)
            with open_simulation(path) as session:
                geom=session.model.geom('dynamic_obstacle_geom_0').id
                self.assertGreater(session.model.geom_rgba[geom,1],session.model.geom_rgba[geom,0])
                speeds=[]
                for _ in range(300):
                    session.step()
                    speeds.append(np.linalg.norm(session.observation.dynamic_obstacles[0].velocity))
                self.assertTrue(any(speed==0 for speed in speeds))
                self.assertTrue(any(speed>0 for speed in speeds))
            args=cli.parser().parse_args(['run','--config',str(path)])
            with redirect_stdout(io.StringIO()),redirect_stderr(io.StringIO()):
                self.assertEqual(cli.worker_request(args),request.worker_request())
            window=ScenarioWindow(directory)
            try:
                window.apply_config(path)
                self.assertEqual(window.dynamic_fields['angle_jitter'].text(),'5.0')
                self.assertEqual(window.scenario(),request.scenario)
                first=window.scenario()
                self.assertEqual(window.scenario(),first)
                with patch.object(window.process,'start') as start,patch.object(QMessageBox,'warning') as warning:
                    window.launch();start.assert_called_once();self.assertFalse(warning.called,warning.call_args_list)
                    import json
                    payload=json.loads(window.pending_scenario)
                    self.assertEqual(len(payload['dynamic_objects']),2)
            finally:
                window.dirty=False;window.close();window.deleteLater();app.processEvents()

    def test_invalid_settings_and_uneven_ground(self):
        for changes in ({'count':True},{'radius':0},{'angle_jitter':.6},{'speed':9},{'motion_seed':-1},{'controller':'unknown'}):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                DynamicObstacleSettings(**changes)
        with self.assertRaises(ValueError):
            create_scenario(corridor=((8,0),),width=3,dynamic_objects=1,terrain='waves')
