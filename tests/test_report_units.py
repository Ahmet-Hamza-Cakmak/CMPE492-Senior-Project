"""Focused UC-01/UC-03 unit checks using synthetic, known observations.

These cover the implemented subset of Chapter 5; they do not claim that future
campaigns, configurable contact filters, or arbitrary target regions exist.
"""
from dataclasses import replace
import json
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from navprobe.monitoring import BodyTelemetry, MonitoringSnapshot, RuntimeMonitor, format_monitoring
from navprobe.scenarios.dynamic import DynamicObstacle, DynamicObstacleSettings, obstacle_controller
from navprobe.scenarios.objects import StaticObjectSettings


class ReportGenerationUnitTests(unittest.TestCase):
    """UC-01: supported population settings and frozen assignment contracts."""

    def test_inclusive_population_and_seed_boundaries(self):
        """1.1.1.4, 1.2.1.5: documented upper endpoints remain usable."""
        for settings_type in (StaticObjectSettings, DynamicObstacleSettings):
            for count, seed in ((0, 0), (30, 2147483647)):
                with self.subTest(settings=settings_type.__name__, count=count):
                    settings = settings_type(count=count, seed=seed)
                    self.assertEqual(settings.count, count)
                    self.assertEqual(settings.seed, seed)
            for changes in ({'count': 31}, {'count': -1}, {'seed': 2147483648}, {'seed': -1}):
                with self.subTest(settings=settings_type.__name__, invalid=changes):
                    with self.assertRaises(ValueError):
                        settings_type(**changes)

    def test_fixed_go_stop_durations_and_speed_limits_are_valid(self):
        """1.1.1.4, 1.2.1.5: equal endpoints intentionally disable variation."""
        settings = DynamicObstacleSettings(
            controller='go-stop', radius=2, height=3, clearance=2,
            min_speed=3, speed=3, max_speed=3,
            angle_jitter=.5, speed_jitter=.5,
            go_min=.01, go_max=.01, stop_min=.02, stop_max=.02,
            motion_seed=2147483647,
        )
        self.assertEqual(settings.go_min, settings.go_max)
        self.assertEqual(settings.stop_min, settings.stop_max)
        for changes in (
            {'min_speed': 3.001}, {'max_speed': 3.001},
            {'go_min': .011}, {'stop_max': .019},
            {'angle_jitter': .500001}, {'speed_jitter': .500001},
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                replace(settings, **changes)

    def test_nonfinite_and_boolean_motion_parameters_are_rejected(self):
        """1.2.1.5, 2.1.1.2: reject numeric-looking invalid configuration."""
        for field in ('radius', 'height', 'clearance', 'speed', 'min_speed',
                      'max_speed', 'angle_jitter', 'speed_jitter', 'go_min',
                      'go_max', 'stop_min', 'stop_max'):
            for value in (float('nan'), float('inf'), float('-inf'), True):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    DynamicObstacleSettings(**{field: value})

    def test_mixed_assignments_must_be_concrete_and_legacy_records_still_resolve(self):
        """1.2.1.4, 1.2.2.1: execution uses a concrete per-object policy."""
        legacy = DynamicObstacle(2, 0, .25, .5, 0, .35)
        for kind in ('bounce', 'go-stop'):
            settings = DynamicObstacleSettings(controller=kind)
            self.assertEqual(obstacle_controller(settings, legacy), kind)
            assigned = replace(legacy, controller=kind)
            self.assertEqual(obstacle_controller(settings, assigned), kind)
            self.assertEqual(obstacle_controller(DynamicObstacleSettings(controller='mixed'), assigned), kind)
            other = 'go-stop' if kind == 'bounce' else 'bounce'
            with self.assertRaisesRegex(ValueError, 'does not match'):
                obstacle_controller(settings, replace(legacy, controller=other))
        with self.assertRaisesRegex(ValueError, 'concrete controller'):
            obstacle_controller(DynamicObstacleSettings(controller='mixed'), legacy)


class ReportResultUnitTests(unittest.TestCase):
    """UC-03: measurement interpretation without a physics/viewer loop."""

    def test_unavailable_measurements_are_distinct_from_negative_results(self):
        """1.1.3.1, 1.2.3.5, 2.2.4.1: unavailable is not collision-free."""
        unknown = MonitoringSnapshot(0, None, None, None, 'running', None)
        self.assertIsNone(unknown.collided)
        text = format_monitoring(unknown)
        self.assertIn('collisions unavailable', text)
        self.assertIn('goal unavailable', text)
        self.assertIn('telemetry unavailable', text)
        self.assertNotIn('arrival', text)
        measured = replace(unknown, collision_count=0, goal_reached=False)
        self.assertFalse(measured.collided)
        self.assertIn('collisions 0', format_monitoring(measured))
        self.assertIn('goal not reached', format_monitoring(measured))

    def test_display_units_and_optional_obstacle_details(self):
        """1.1.3.1, 2.2.4.1: ASCII-safe units and explicit telemetry scope."""
        robot = BodyTelemetry('robot', 1.25, -2, math.pi / 2, .5, .125)
        obstacle = BodyTelemetry('dynamic_obstacle_0', 3, 4, -.25, 0, None)
        snapshot = MonitoringSnapshot(3, 1, True, 2, 'closed', robot, (obstacle,), 5, None)
        compact = format_monitoring(snapshot)
        self.assertIn('alpha 1.571 rad', compact)
        self.assertIn('speed 0.500 m/s', compact)
        self.assertIn('acceleration 0.125 m/s^2', compact)
        self.assertIn('arrival 2.00 s', compact)
        self.assertIn('requested 5x / actual measuring', compact)
        self.assertNotIn(obstacle.id, compact)
        detailed = format_monitoring(replace(snapshot, achieved_speed=1.25), include_obstacles=True)
        self.assertIn('actual 1.25x', detailed)
        self.assertIn(obstacle.id, detailed)
        self.assertIn('acceleration unavailable', detailed)
        self.assertTrue(detailed.isascii())

    def test_serialized_results_are_detached_and_keep_machine_readable_types(self):
        """1.2.4.7, 2.2.4.1: callers can consume values without parsing text."""
        robot = BodyTelemetry('robot', 1, 2, 0, .3, None)
        obstacle = BodyTelemetry('dynamic_obstacle_0', 3, 4, 0, .2, None)
        snapshot = MonitoringSnapshot(2, 1, False, None, 'interrupted', robot, (obstacle,))
        payload = snapshot.to_dict()
        decoded = json.loads(json.dumps(payload))
        self.assertIs(decoded['goal_reached'], False)
        self.assertIsNone(decoded['time_to_goal'])
        self.assertEqual(decoded['collision_count'], 1)
        self.assertEqual(decoded['dynamic_obstacles'][0]['speed'], .2)
        payload['robot']['x'] = 100
        payload['dynamic_obstacles'][0]['speed'] = 10
        self.assertEqual(snapshot.robot.x, 1)
        self.assertEqual(snapshot.dynamic_obstacles[0].speed, .2)

    def test_yaw_and_vector_acceleration_for_constant_speed_direction_change(self):
        """UC-03, 2.2.4.1: acceleration uses velocity change, not speed alone."""
        monitor = RuntimeMonitor(SimpleNamespace(njnt=0))
        yaw = 3 * math.pi / 4
        quaternion = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        first = monitor._telemetry('robot', (1, 2, 3), quaternion, (3, 0, 7), 10)
        self.assertAlmostEqual(first.alpha, yaw)
        self.assertEqual(first.speed, 3)  # Vertical velocity is excluded.
        self.assertIsNone(first.acceleration)
        second = monitor._telemetry('robot', (1, 2, 3), quaternion, (-3, 0, 7), 12)
        self.assertEqual(second.speed, 3)
        self.assertEqual(second.acceleration, 3)
        duplicate = monitor._telemetry('robot', (1, 2, 3), quaternion, (-3, 0, 7), 12)
        self.assertEqual(duplicate.acceleration, 3)  # Zero dt must not divide by zero.

    def test_arrival_collision_and_terminal_status_remain_independent(self):
        """1.2.3.3-.5, 1.2.4.2: first arrival survives later collision/cancel/error."""
        # A synthetic simulator adapter isolates monitoring from contact physics.
        model = SimpleNamespace(
            njnt=1, jnt_bodyid=np.array([1]), body_rootid=np.array([0, 1, 0]),
            geom_bodyid=np.array([1, 2]), geom_type=np.array([2, 2]),
            body=lambda index: SimpleNamespace(name='robot'),
            geom=lambda index: SimpleNamespace(name='obstacle'),
        )
        data = SimpleNamespace(time=50., ncon=0, contact=[],
            xpos=np.array([[0., 0., 0.], [0., 0., .3], [2., 0., .3]]),
            xquat=np.array([[1., 0., 0., 0.]] * 3))
        contact = SimpleNamespace(geom1=0, geom2=1, dist=0.)
        with patch('navprobe.scenarios.spatial.placement_geometry',
                   return_value=SimpleNamespace(anchors=((0, 0), (1, 0)))), \
             patch('mujoco.mj_objectVelocity'):
            monitor = RuntimeMonitor(model, SimpleNamespace(closed=False))
            monitor.reset(data)
            data.time = 50.5
            data.xpos[1, 0] = 1
            data.contact, data.ncon = [contact, contact], 2
            arrived = monitor.update(data)
            self.assertEqual(arrived.time_to_goal, .5)
            self.assertTrue(arrived.goal_reached)
            self.assertEqual(arrived.collision_count, 1)  # Two contact points, one episode.
            data.time = 51
            data.xpos[1, 0] = 0
            data.contact, data.ncon = [], 0
            monitor.update(data)
            data.time = 52
            data.contact, data.ncon = [contact], 1
            later = monitor.update(data)
            self.assertEqual(later.collision_count, 2)
            self.assertEqual(later.elapsed_time, 2)  # Relative to start, not absolute clock.
            for status in ('closed', 'interrupted', 'error'):
                finished = monitor.finish(status)
                self.assertEqual(finished.status, status)
                self.assertTrue(finished.goal_reached)
                self.assertEqual(finished.time_to_goal, .5)
                self.assertEqual(finished.collision_count, 2)
            self.assertEqual(arrived.collision_count, 1)  # Earlier snapshot stays unchanged.


if __name__ == '__main__':
    unittest.main()
