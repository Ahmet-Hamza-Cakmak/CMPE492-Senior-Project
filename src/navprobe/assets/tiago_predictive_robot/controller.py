"""Term-project predictive DWA adapted to continuous NavProbe maps.

The global route uses NavProbe A*. Tracking uses measured laser/sonar hits,
never simulator obstacle velocities or motion controllers. Forecasts assume
constant velocity; unpredictable stops and bounces require new observations.
"""
import numpy as np
from shapely import points, distance, contains_xy
from shapely.ops import unary_union

from ..tiago_robot.controller import SensorNavigator
from ...scenarios.spatial import placement_geometry
from ...scenarios.population import static_objects
from .dwa import DynamicWindowPlanner
from .obstacle_tracker import ObstacleTracker


class GeometryDWA(DynamicWindowPlanner):
    """Use exact generated floor/box geometry instead of course wall tiles."""
    def minimum_clearance(self, trajectory, *args, **kwargs):
        clearance = super().minimum_clearance(trajectory, *args, **kwargs)
        xy = trajectory[:, :2]
        if not contains_xy(self.map_free, xy[:, 0], xy[:, 1]).all():
            return min(clearance, -1.)
        margin = self.robot_radius + self.safety_margin
        margin += self.max_speed * self.prediction_step / 2
        mapped = float(distance(points(xy), self.map_free.boundary).min()) - margin
        return min(clearance, mapped)


class PredictiveNavigator(SensorNavigator):
    """Sensor-only motion estimates, predictive DWA and known-map A* routing."""
    def __init__(self, model, scenario, *, resolution=.25, clearance=None):
        super().__init__(model, scenario, resolution=resolution, clearance=clearance)
        floor = placement_geometry(scenario).floor
        boxes = [obj.footprint() for obj in static_objects(scenario)]
        self.mapped_free = floor.difference(unary_union(boxes)) if boxes else floor
        self.dwa = GeometryDWA()
        self.dwa.robot_radius = self.radius
        self.dwa.safety_margin = .05
        self.dwa.map_free = self.mapped_free
        self.tracker = ObstacleTracker(np.empty((0, 2)), 1.)
        self.last_tracks = []

    def reset(self):
        super().reset()
        if hasattr(self, 'tracker'):
            self.tracker.tracks = []
        self.last_tracks = []

    def _select_command(self, pose, speed, turn, target, hits):
        # Reject known static surfaces before tracking. Empty wall tiles select
        # the upstream constant-velocity forecast rather than its tile bounce rule.
        if len(hits):
            hits = hits[distance(points(hits), self.mapped_free.boundary) > .08]
        self.last_tracks = self.tracker.update(self.last_time, hits, pose[:2])
        command = self.dwa.select_command(
            pose, speed, turn, target, np.empty((0, 2)), np.empty((0, 2)),
            1., 2., 1., .3, moving_obstacles=self.last_tracks)
        self.last_status = 'predictive_command_selected'
        return command
