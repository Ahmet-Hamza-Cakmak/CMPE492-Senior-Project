"""Connected-component checks for implemented parts of report UC-01 and UC-02.

These cases use real configuration, geometry, physics and monitoring. Scripted
controllers place the robot in known states to make outcome assertions precise;
they do not claim that a navigation algorithm can solve those tasks.
"""

from dataclasses import FrozenInstanceError
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

import mujoco
import numpy as np

from navprobe import (
    Corridor,
    Scenario,
    StaticBox,
    StaticObjectSettings,
    export_scenario,
    generate_environment,
    load_config,
    load_preset,
    open_simulation,
    prepare_run,
)


class ScriptedPoseController:
    """Test controller injecting known poses before actual MuJoCo steps."""

    def __init__(self, positions):
        self.positions = positions
        self.close_calls = 0

    def reset(self, model, data, context):
        self.index = 0

    def step(self, model, data, context):
        data.qpos[:3] = (self.positions[self.index], 0, model.qpos0[2])
        data.qvel[:] = 0
        data.ctrl[:] = 0
        self.index += 1

    def close(self):
        self.close_calls += 1


class ReportExecutionIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)

    @staticmethod
    def populated_corridor():
        return Scenario(
            (Corridor(8),),
            width=3,
            objects=StaticObjectSettings(count=1),
            static_objects=(StaticBox(3, 0, .4, .4, .4),),
        )

    def test_collision_and_later_goal_arrival_remain_independent(self):
        """UC-02; 1.2.3.3-.5 and 1.2.4.2: a collision is not arrival failure."""
        controller = ScriptedPoseController((2.72, 2.72, 1, 8, 7))
        with open_simulation(
            scenario=self.populated_corridor(), robot="simple_robot",
            auto_follow=False, controller=controller,
        ) as session:
            # The first two poses physically intersect one static box. Its
            # multiple contact points form a single sustained collision event.
            snapshots = []
            for _ in range(5):
                session.step()
                snapshots.append(session.monitoring)
            self.assertEqual([s.collision_count for s in snapshots], [1] * 5)
            self.assertEqual([s.goal_reached for s in snapshots],
                             [False, False, False, True, True])
            self.assertAlmostEqual(snapshots[3].time_to_goal,
                                   4 * session.model.opt.timestep)
            self.assertEqual(snapshots[4].time_to_goal,
                             snapshots[3].time_to_goal)
            self.assertTrue(snapshots[-1].collided)
            self.assertEqual(snapshots[-1].status, "running")
            # Old snapshots must not be modified when the robot later arrives.
            self.assertFalse(snapshots[0].goal_reached)
            self.assertIsNone(snapshots[0].time_to_goal)
            with self.assertRaises(FrozenInstanceError):
                snapshots[0].collision_count = 99
        self.assertEqual(session.results.status, "closed")
        self.assertTrue(session.results.goal_reached)
        self.assertEqual(session.results.collision_count, 1)
        self.assertEqual(controller.close_calls, 1)

    def test_managed_full_zip_error_retains_measurements_and_cleans_resources(self):
        """UC-02 alternative flow; 1.2.2.3, 1.2.3.1/.5, 1.2.4.7."""
        archive = self.root / "managed-full.zip"
        manifest = {
            "version": 1, "name": "Known failure", "mode": "full",
            "scene": "scene.xml", "controller": "controller.py",
        }
        scene = """<mujoco><option gravity="0 0 0"/><worldbody>
          <geom name="ground" type="plane" size="5 5 .1"/>
          <geom name="wall" type="box" pos="1 0 .5" size=".1 1 .5"/>
          <body name="robot" pos="0 0 .5"><freejoint/>
            <geom type="sphere" size=".2" mass="1"/>
          </body></worldbody></mujoco>"""
        code = """class Controller:
    def __init__(self):
        self.close_calls = 0
    def reset(self, model, data, context):
        self.root = context.root
        self.steps = 0
    def step(self, model, data, context):
        self.steps += 1
        if self.steps == 3:
            raise RuntimeError('controlled step failure')
        data.qpos[0] = .75 if self.steps == 1 else 0
        data.qvel[:] = 0
    def close(self):
        self.close_calls += 1
        self.root_existed_on_close = self.root.exists()
def create_controller():
    return Controller()
"""
        with zipfile.ZipFile(archive, "w") as output:
            output.writestr("experiment.json", json.dumps(manifest))
            output.writestr("scene.xml", scene)
            output.writestr("controller.py", code)
        original_path = sys.path[:]
        with self.assertRaisesRegex(RuntimeError, "controlled step failure"):
            with open_simulation(package=archive, trust_package=True) as session:
                controller = session.controller
                extracted = session.context.root
                session.step(2)
                before_failure = session.monitoring
                self.assertEqual(before_failure.collision_count, 1)
                # A supplied environment has no generated mission. Unknown is
                # deliberately distinct from reporting a failed goal attempt.
                self.assertIsNone(before_failure.goal_reached)
                self.assertIsNone(before_failure.time_to_goal)
                session.step()
        self.assertTrue(session.closed)
        self.assertEqual(session.results.status, "error")
        self.assertEqual(session.results.elapsed_time, before_failure.elapsed_time)
        self.assertEqual(session.results.robot, before_failure.robot)
        self.assertEqual(session.results.collision_count, 1)
        self.assertIsNone(session.results.goal_reached)
        self.assertEqual(controller.close_calls, 1)
        self.assertTrue(controller.root_existed_on_close)
        self.assertFalse(extracted.exists())
        self.assertEqual(sys.path, original_path)
        self.assertFalse(any(
            str(extracted) in str(getattr(module, "__file__", ""))
            for module in list(sys.modules.values())
        ))
        session.close()
        self.assertEqual(controller.close_calls, 1)
        self.assertEqual(session.results.status, "error")
        self.assertEqual(set(self.root.iterdir()), {archive})

    def test_invalid_saved_geometry_is_rejected_before_controller_initialization(self):
        """UC-01 rejection and UC-02 precondition; 1.2.1.5, 1.2.2.3."""
        saved = export_scenario(self.populated_corridor(), self.root / "case.json")
        payload = json.loads(saved.read_text())
        payload["static_objects"][0]["y"] = 10
        saved.write_text(json.dumps(payload))
        controller = ScriptedPoseController((0,))
        with self.assertRaisesRegex(ValueError, "wall|protected"):
            open_simulation(
                scenario=saved, robot="simple_robot", auto_follow=False,
                controller=controller,
            )
        self.assertFalse(hasattr(controller, "index"))
        self.assertEqual(controller.close_calls, 0)
        self.assertEqual(set(self.root.iterdir()), {saved})

    def test_imported_multi_robot_scene_reports_unavailable_measurements(self):
        """UC-02/UC-03; 1.2.3.5: never infer a mission or select an arbitrary robot."""
        scene = self.root / "two-robots.xml"
        scene.write_text("""<mujoco><option gravity="0 0 0"/>
          <worldbody>
            <body name="robot_a" pos="0 0 .5"><freejoint/>
              <geom type="sphere" size=".2" mass="1"/></body>
            <body name="robot_b" pos="2 0 .5"><freejoint/>
              <geom type="sphere" size=".2" mass="1"/></body>
          </worldbody></mujoco>""")
        with open_simulation(scene=scene) as session:
            session.step(20)
            result = session.results
            self.assertGreater(result.elapsed_time, 0)
            self.assertIsNone(result.robot)
            self.assertIsNone(result.collision_count)
            self.assertIsNone(result.collided)
            self.assertIsNone(result.goal_reached)
            self.assertIsNone(result.time_to_goal)
            self.assertEqual(result.status, "running")
        self.assertEqual(session.results.status, "closed")
        self.assertEqual(set(self.root.iterdir()), {scene})


@unittest.skipUnless(importlib.util.find_spec("scenic"), "Requires Scenic")
class ReportPopulationIntegrationTests(unittest.TestCase):
    def test_combined_toml_pipeline_executes_without_automatic_exports(self):
        """UC-01/UC-02; 1.2.1.1/.4, 1.2.2.1/.2, 1.2.3.2/.6."""
        class Observer:
            def reset(self, model, data, context):
                self.map = context.scenario
                self.seen = []

            def step(self, model, data, context):
                self.seen.append(context.observation)
                self.assert_current(model, data, context.observation)

            @staticmethod
            def assert_current(model, data, observation):
                # The controller consumes public current state rather than the
                # private policies used to move these actual mocap bodies.
                assert observation.time == data.time
                for index, agent in enumerate(observation.dynamic_obstacles):
                    np.testing.assert_allclose(
                        agent.position,
                        data.body(f"dynamic_obstacle_{index}").xpos,
                    )
                    assert not hasattr(agent, "controller")

            def close(self):
                self.closed = True

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "combined.toml"
            path.write_text('''version = 1
[scenario]
corridor = [[12, 0]]
width = 4.0
static_objects = 2
object_seed = 7
object_min_size = 0.3
object_max_size = 0.4
dynamic_objects = 3
dynamic_controller = "mixed"
dynamic_seed = 7
motion_seed = 11
dynamic_go_min = 0.1
dynamic_go_max = 0.2
dynamic_stop_min = 0.1
dynamic_stop_max = 0.2
[run]
robot = "tiago_robot"
auto_follow = false
[output]
xml = "requested.xml"
json = "requested.json"
''')
            config = load_config(path)
            request = prepare_run(config)
            self.assertEqual(len(request.scenario.static_objects), 2)
            self.assertEqual(len(request.scenario.dynamic_objects), 3)
            self.assertAlmostEqual(request.scenario.objects.robot_radius,
                                   request.footprint.radius)
            observer = Observer()
            with open_simulation(request, controller=observer) as session:
                initial = session.observation
                self.assertEqual(len(observer.map.static_objects), 2)
                self.assertEqual(observer.map.dynamics.count, 0)
                self.assertIsNone(observer.map.dynamic_objects)
                for index, obj in enumerate(request.scenario.static_objects):
                    geom = session.model.geom(f"static_box_{index}")
                    np.testing.assert_allclose(geom.pos[:2], (obj.x, obj.y))
                session.step(120)
                final = session.observation
                self.assertNotEqual(initial.dynamic_obstacles,
                                    final.dynamic_obstacles)
                self.assertEqual(len(session.monitoring.dynamic_obstacles), 3)
                self.assertEqual(len(observer.seen), 120)
                session.reset()
                self.assertEqual(session.observation, initial)
                self.assertEqual(session.monitoring.elapsed_time, 0)
                session.step(120)
                self.assertEqual(session.observation, final)
            self.assertTrue(observer.closed)
            # Merely naming destinations in a config must not turn execution
            # into automatic case persistence or a tested-scenario archive.
            self.assertEqual(set(root.iterdir()), {path})
            saved = export_scenario(request.preset, config.json_output)
            with patch.dict("sys.modules", {"scenic": None}):
                restored = load_preset(saved)
                self.assertEqual(restored, request.preset)
                generated = generate_environment(restored, config.xml_output)
                model = mujoco.MjModel.from_xml_path(str(generated.path))
            self.assertEqual(model.nmocap, 3)
            self.assertEqual(
                sum((model.geom(i).name or "").startswith("static_box_")
                    for i in range(model.ngeom)),
                2,
            )
            self.assertEqual(set(root.iterdir()), {path, saved, generated.path})
