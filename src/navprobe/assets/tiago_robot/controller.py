"""Known-map A* with sensor-based DWA for the bundled TIAGo base.

NavProbe implementation of the term project's control approach, adapted to
continuous generated geometry instead of its course-specific tile map.
Local range hits are treated as stationary until the next control update.
"""
import math
from pathlib import Path

import numpy as np
from shapely import contains_xy
from shapely.ops import unary_union

from ...footprint import estimate_robot_footprint
from ...navigation import plan_scenario
from ...scenarios.population import static_objects
from ...scenarios.spatial import placement_geometry


class SensorNavigator:
    """Velocity-servo differential drive; local commands are selected at 10 Hz."""
    wheel_radius = .098
    track = .4044
    control_period = .1
    max_speed = .4
    max_turn = 1.
    acceleration = .6
    turn_acceleration = 2.
    horizon = 1.5
    prediction_step = .1
    goal_tolerance = .25

    def __init__(self, model, scenario, *, resolution=.25, clearance=None):
        if scenario.terrain.mode != 'flat':
            raise ValueError('TIAGo DWA navigation supports flat generated layouts only.')
        self.model, self.closed = model, scenario.closed
        radius = estimate_robot_footprint(Path(__file__).with_name('robot.xml')).radius
        self.radius = max(radius, scenario.objects.robot_radius)
        minimum = self.radius + .05
        if clearance is not None and clearance < minimum:
            raise ValueError(f'TIAGo navigation clearance must be at least {minimum:.3f} m for its footprint and tracking margin.')
        self.clearance = max(.5, minimum) if clearance is None else clearance
        self.plan = plan_scenario(scenario, resolution=resolution, clearance=self.clearance)
        geometry = placement_geometry(scenario)
        self.free_space = geometry.floor.buffer(-self.radius-.02)
        obstacles = [obj.footprint() for obj in static_objects(scenario)]
        if obstacles:
            self.free_space = self.free_space.difference(unary_union(obstacles).buffer(self.radius+.02))
        # Short waypoints make the same local controller work with A* shortcuts
        # and the ordered anchors of closed layouts.
        points = [self.plan.points[0]]
        for a, b in zip(self.plan.points, self.plan.points[1:]):
            count = max(1, math.ceil(math.dist(a, b)/.35))
            points.extend(tuple(np.asarray(a)+(np.asarray(b)-a)*i/count) for i in range(1,count+1))
        self.waypoints = np.asarray(points)
        self.body = model.body('base_link').id
        self.actuators = [model.actuator(f'wheel_{side}_joint_vel').id for side in ('left','right')]
        self.wheel_dofs = [int(model.joint(f'wheel_{side}_joint').dofadr[0]) for side in ('left','right')]
        names = [(f'laser{i:02d}',10.) for i in range(19)]
        names += [(f'sonar_{side}',4.) for side in ('left','back','right')]
        self.sensors = [(int(model.sensor(name).adr[0]), model.site(name).id, cutoff) for name,cutoff in names]
        self.reset()

    def reset(self):
        self.waypoint = 1
        self.laps = 0
        self.finished = self.lost = False
        self.last_time = -1.
        self.next_control_time = 0.
        self.command = (0., 0.)
        self.last_obstacle_points = np.empty((0,2))
        self.last_status = 'not_updated'

    def read_obstacle_points(self, data):
        points = []
        for address, site, cutoff in self.sensors:
            distance = float(data.sensordata[address])
            if math.isfinite(distance) and 0 <= distance < cutoff:
                direction = data.site_xmat[site].reshape(3,3)[:,2]
                points.append((data.site_xpos[site]+distance*direction)[:2].copy())
        return np.asarray(points).reshape(-1,2)

    def _select_command(self, pose, speed, turn, target, hits):
        """Score vectorised unicycle rollouts inside a reachable velocity window."""
        dv, dw = self.acceleration*self.control_period, self.turn_acceleration*self.control_period
        speed = float(np.clip(speed,0,self.max_speed))
        turn = float(np.clip(turn,-self.max_turn,self.max_turn))
        speeds = np.linspace(max(0,speed-dv),min(self.max_speed,speed+dv),5)
        turns = np.linspace(max(-self.max_turn,turn-dw),min(self.max_turn,turn+dw),15)
        if turns[0] <= 0 <= turns[-1]:
            turns = np.unique(np.append(turns,0.))
        v, w = (values.ravel() for values in np.meshgrid(speeds,turns))
        times = np.arange(0,self.horizon+self.prediction_step/2,self.prediction_step)
        angles = pose[2]+w[:,None]*times
        # Integrate at segment midpoints, including the initial point in checks.
        mid = pose[2]+w[:,None]*(times[1:]-self.prediction_step/2)
        x = np.column_stack((np.full(len(v),pose[0]),pose[0]+np.cumsum(v[:,None]*np.cos(mid)*self.prediction_step,axis=1)))
        y = np.column_stack((np.full(len(v),pose[1]),pose[1]+np.cumsum(v[:,None]*np.sin(mid)*self.prediction_step,axis=1)))
        safe = contains_xy(self.free_space,x,y).all(axis=1)
        clearance = np.full(len(v),1.)
        if len(hits):
            distances = np.hypot(x[:,:,None]-hits[None,None,:,0],y[:,:,None]-hits[None,None,:,1])
            clearance = distances.min(axis=(1,2))-self.radius-.04
            stopping = v*v/(2*self.acceleration)+v*self.control_period+self.max_speed*self.prediction_step/2
            safe &= clearance > stopping
        distance = np.hypot(x[:,-1]-target[0],y[:,-1]-target[1])
        initial = math.hypot(pose[0]-target[0],pose[1]-target[1])
        desired_yaw = np.arctan2(target[1]-y[:,-1],target[0]-x[:,-1])
        alignment = np.cos(desired_yaw-angles[:,-1])
        score = (initial-distance)/self.max_speed + .25*alignment + .1*v/self.max_speed
        score += .1*np.clip(clearance,0,1)
        score[~safe] = -np.inf
        if not safe.any():
            self.last_status = 'no_admissible_trajectory'
            return 0.,0.
        best = int(np.argmax(score))
        self.last_status = 'command_selected'
        return float(v[best]),float(w[best])

    def update(self, data):
        import mujoco
        if data.time < self.last_time:
            self.reset()
        self.last_time = float(data.time)
        if data.time+1e-9 >= self.next_control_time:
            # Refresh Cartesian state and sensors at the actual current qpos.
            mujoco.mj_forward(self.model,data)
            position = data.xpos[self.body,:2]
            rotation = data.xmat[self.body].reshape(3,3)
            pose = (*position,math.atan2(rotation[1,0],rotation[0,0]))
            goal_distance = np.linalg.norm(position-self.waypoints[-1])
            if self.waypoint == len(self.waypoints)-1 and goal_distance <= self.goal_tolerance:
                if self.closed:
                    self.laps += 1
                    self.waypoint = 1
                else:
                    self.finished = True
            while self.waypoint < len(self.waypoints)-1 and np.linalg.norm(position-self.waypoints[self.waypoint]) < .3:
                self.waypoint += 1
            left,right = data.qvel[self.wheel_dofs]
            speed = self.wheel_radius*(left+right)/2
            turn = self.wheel_radius*(right-left)/self.track
            self.last_obstacle_points = self.read_obstacle_points(data)
            self.command = ((0.,0.) if self.finished else self._select_command(pose,speed,turn,self.waypoints[self.waypoint],self.last_obstacle_points))
            self.next_control_time = float(data.time)+self.control_period
        speed, turn = self.command
        wheel_speeds = ((speed-turn*self.track/2)/self.wheel_radius,
                        (speed+turn*self.track/2)/self.wheel_radius)
        for actuator, command in zip(self.actuators,wheel_speeds):
            data.ctrl[actuator] = np.clip(command,*self.model.actuator_ctrlrange[actuator])
