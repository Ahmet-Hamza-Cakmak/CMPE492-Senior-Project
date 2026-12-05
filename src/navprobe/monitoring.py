"""Shared current measurements; no automatic recording or controller decisions."""
from dataclasses import dataclass, asdict
import math
import numpy as np


@dataclass(frozen=True)
class BodyTelemetry:
    id: str
    x: float
    y: float
    alpha: float  # yaw, radians CCW from world +X
    speed: float  # planar m/s
    acceleration: float | None  # planar acceleration magnitude, m/s²


@dataclass(frozen=True)
class MonitoringSnapshot:
    elapsed_time: float
    collision_count: int | None
    goal_reached: bool | None
    time_to_goal: float | None
    status: str
    robot: BodyTelemetry | None
    dynamic_obstacles: tuple[BodyTelemetry, ...] = ()
    requested_speed: float | None = None
    achieved_speed: float | None = None

    @property
    def collided(self):
        return None if self.collision_count is None else self.collision_count > 0

    def to_dict(self):
        return asdict(self)


def format_monitoring(snapshot, *, include_obstacles=False):
    s=snapshot
    goal='unavailable' if s.goal_reached is None else ('reached' if s.goal_reached else 'not reached')
    collisions='unavailable' if s.collision_count is None else str(s.collision_count)
    text=f'{s.status} | simulation {s.elapsed_time:.2f} s | collisions {collisions} | goal {goal}'
    if s.time_to_goal is not None:
        text+=f' | arrival {s.time_to_goal:.2f} s'
    if s.requested_speed is not None:
        actual="measuring" if s.achieved_speed is None else f"{s.achieved_speed:.2f}x"
        text+=f" | playback requested {s.requested_speed:g}x / actual {actual}"
    if s.robot:
        r=s.robot
        acceleration='unavailable' if r.acceleration is None else f'{r.acceleration:.3f} m/s^2'
        text+=f'\nx {r.x:.3f} m | y {r.y:.3f} m | alpha {r.alpha:.3f} rad | speed {r.speed:.3f} m/s | acceleration {acceleration}'
    else:
        text+='\nRobot telemetry unavailable (no unique articulated robot root).'
    if include_obstacles:
        for obj in s.dynamic_obstacles:
            acceleration="unavailable" if obj.acceleration is None else f"{obj.acceleration:.3f} m/s^2"
            text+=f"\n{obj.id}: x {obj.x:.3f} m, y {obj.y:.3f} m, alpha {obj.alpha:.3f} rad, speed {obj.speed:.3f} m/s, acceleration {acceleration}"
    return text


class RuntimeMonitor:
    def __init__(self,model,scenario=None):
        self.model=model
        roots={int(model.body_rootid[model.jnt_bodyid[j]]) for j in range(model.njnt)}-{0}
        self.root=next(iter(roots)) if len(roots)==1 else None
        self.goal=None
        self.tolerance=.25
        if scenario is not None and not scenario.closed and self.root is not None:
            from .scenarios.spatial import placement_geometry
            anchors=placement_geometry(scenario).anchors
            if anchors:
                self.goal=np.asarray(anchors[-1])[:2]
        self.start=None
        self.previous={}
        self.active=set()
        self.count=0
        self.arrival=None
        self.status='running'
        self.snapshot=None

    def reset(self,data,observation=None):
        self.snapshot=None
        self.start=float(data.time)
        self.previous={};self.active=set();self.count=0;self.arrival=None;self.status='running'
        return self.update(data,observation)

    def _telemetry(self,key,position,quaternion,velocity,t):
        w,x,y,z=quaternion
        alpha=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        velocity=np.asarray(velocity,dtype=float)[:2]
        previous=self.previous.get(key)
        acceleration=None
        if previous is not None:
            dt=t-previous[0]
            if dt>1e-12:
                acceleration=float(np.linalg.norm(velocity-previous[1])/dt)
            else:
                acceleration=previous[2]
        self.previous[key]=(t,velocity.copy(),acceleration)
        return BodyTelemetry(key,float(position[0]),float(position[1]),alpha,float(np.linalg.norm(velocity)),acceleration)

    def update(self,data,observation=None):
        import mujoco
        t=float(data.time)
        if self.start is None or t<self.start or (self.snapshot and t-self.start<self.snapshot.elapsed_time-1e-10):
            return self.reset(data,observation)
        robot=None
        if self.root is not None:
            velocity=np.zeros(6)
            mujoco.mj_objectVelocity(self.model,data,mujoco.mjtObj.mjOBJ_BODY,self.root,velocity,0)
            robot=self._telemetry(self.model.body(self.root).name or str(self.root),data.xpos[self.root],data.xquat[self.root],velocity[3:],t)
            contacts=set()
            for contact in data.contact[:data.ncon]:
                a,b=int(contact.geom1),int(contact.geom2)
                if a<0 or b<0 or contact.dist>0:
                    continue
                ra,rb=(int(self.model.body_rootid[self.model.geom_bodyid[g]]) for g in (a,b))
                if (ra==self.root)==(rb==self.root):
                    continue
                other=b if ra==self.root else a
                name=(self.model.geom(other).name or '').lower()
                if self.model.geom_type[other] in (mujoco.mjtGeom.mjGEOM_PLANE,mujoco.mjtGeom.mjGEOM_HFIELD) or 'floor' in name or 'ground' in name:
                    continue
                # One event per external body/geom contact episode, independent of contact points.
                body=int(self.model.geom_bodyid[other])
                contacts.add(('body',body) if body else ('geom',other))
            self.count+=len(contacts-self.active)
            self.active=contacts
            if self.goal is not None and self.arrival is None and np.linalg.norm(np.array([robot.x,robot.y])-self.goal)<=self.tolerance:
                self.arrival=t-self.start
        agents=tuple(self._telemetry(obj.id,obj.position,obj.orientation,obj.velocity,t) for obj in (observation.dynamic_obstacles if observation else ()))
        elapsed=t-self.start
        self.snapshot=MonitoringSnapshot(elapsed,self.count if self.root is not None else None,None if self.goal is None else self.arrival is not None,self.arrival,self.status,robot,agents)
        return self.snapshot

    def finish(self,status):
        from dataclasses import replace
        self.status=status
        if self.snapshot:
            self.snapshot=replace(self.snapshot,status=status)
        return self.snapshot
