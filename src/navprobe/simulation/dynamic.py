"""Kinematic bouncing cylinders with seeded reflection perturbations.

Motion policies are simulator-side. Controllers receive copied current states,
not these policy instances. Swept paths prevent stepping through thin walls.
"""
from dataclasses import replace
import math
import random

import numpy as np
from shapely.geometry import Point, LineString
from shapely.prepared import prep

from ..world import WorldView, SimulationObservation, DynamicObstacleState


def reflect_velocity(velocity, inward_normal, settings, rng):
    """Perturb reflected incidence angle and incoming speed by relative fractions."""
    velocity=np.asarray(velocity,dtype=float)
    normal=np.asarray(inward_normal,dtype=float)
    normal=normal/np.linalg.norm(normal)
    speed=float(np.linalg.norm(velocity))
    reflected=velocity-2*np.dot(velocity,normal)*normal
    phi=math.atan2(normal[0]*reflected[1]-normal[1]*reflected[0],np.dot(normal,reflected))
    phi*=1+rng.uniform(-settings.angle_jitter,settings.angle_jitter)
    phi=float(np.clip(phi,-math.pi/2+1e-5,math.pi/2-1e-5))
    speed=float(np.clip(speed*(1+rng.uniform(-settings.speed_jitter,settings.speed_jitter)),settings.min_speed,settings.max_speed))
    tangent=np.array([-normal[1],normal[0]])
    return speed*(math.cos(phi)*normal+math.sin(phi)*tangent)


class BounceMotion:
    def __init__(self, settings, region, index):
        self.settings=settings
        self.region=region
        self.prepared=prep(region)
        self.rng=random.Random(settings.motion_seed+index*1000003)
        self.bounces=0
        # Boundary segments also handle non-axis-aligned walls and circular rooms.
        rings=[]
        polygons=list(region.geoms) if region.geom_type=='MultiPolygon' else [region]
        for polygon in polygons:
            rings.append(np.asarray(polygon.exterior.coords))
            rings.extend(np.asarray(ring.coords) for ring in polygon.interiors)
        self.a=np.concatenate([ring[:-1] for ring in rings])
        self.edge=np.concatenate([ring[1:]-ring[:-1] for ring in rings])
        self.length2=np.sum(self.edge*self.edge,axis=1)

    def _wall_hit(self, position, delta):
        if self.prepared.covers(LineString((position,position+delta))):
            return None
        low,high=0.,1.
        # Find the first exit, including segments which later re-enter free space.
        for _ in range(32):
            middle=(low+high)/2
            if self.prepared.covers(LineString((position,position+delta*middle))):
                low=middle
            else:
                high=middle
        hit=position+delta*low
        t=np.clip(np.sum((hit-self.a)*self.edge,axis=1)/np.maximum(self.length2,1e-30),0,1)
        nearest=self.a+t[:,None]*self.edge
        index=int(np.argmin(np.sum((hit-nearest)**2,axis=1)))
        edge=self.edge[index]
        normal=np.array([-edge[1],edge[0]])
        normal/=np.linalg.norm(normal)
        if np.dot(delta,normal)>0:
            normal=-normal
        return low,normal

    @staticmethod
    def _circle_hit(position,delta,center,radius):
        offset=position-center
        a=float(np.dot(delta,delta))
        if a < 1e-30:
            return None
        if np.dot(offset,offset) <= radius*radius+1e-10:
            # If another body moved into us, permit escape rather than trapping it.
            if np.dot(delta,offset)>=0:
                return None
            normal=offset/(np.linalg.norm(offset) or 1)
            if np.linalg.norm(normal)<.5:
                normal=-delta/np.linalg.norm(delta)
            return 0.,normal
        b=float(np.dot(offset,delta))
        discriminant=b*b-a*(float(np.dot(offset,offset))-radius*radius)
        if discriminant<0:
            return None
        fraction=(-b-math.sqrt(discriminant))/a
        if not 0<=fraction<=1:
            return None
        normal=position+fraction*delta-center
        return fraction,normal/np.linalg.norm(normal)

    def advance(self, position, velocity, dt, circles=()):
        position=np.asarray(position,dtype=float).copy()
        velocity=np.asarray(velocity,dtype=float).copy()
        remaining=dt
        for _ in range(8):
            delta=velocity*remaining
            if np.linalg.norm(delta)<1e-12:
                break
            hit=self._wall_hit(position,delta)
            for center,radius in circles:
                other=self._circle_hit(position,delta,np.asarray(center),radius)
                if other is not None and (hit is None or other[0]<hit[0]):
                    hit=other
            if hit is None:
                position+=delta
                break
            fraction,normal=hit
            position+=delta*max(0,fraction-1e-7)
            candidate=position+normal*1e-7
            if self.prepared.covers(Point(candidate)):
                position=candidate
            velocity=reflect_velocity(velocity,normal,self.settings,self.rng)
            self.bounces+=1
            remaining*=1-fraction
        return position,velocity


class GoStopMotion(BounceMotion):
    """Sample each phase duration at runtime, preserving heading across pauses."""
    def __init__(self, settings, region, index):
        super().__init__(settings, region, index)
        # Independent stream keeps duration draws separate from reflection jitter.
        self.phase_rng=random.Random(settings.motion_seed+index*1000003+7919)
        self.moving=True
        self.remaining=self.phase_rng.uniform(settings.go_min,settings.go_max)
        self.travel_velocity=None

    def advance(self, position, velocity, dt, circles=()):
        position=np.asarray(position,dtype=float).copy()
        if self.travel_velocity is None:
            self.travel_velocity=np.asarray(velocity,dtype=float).copy()
        while dt > 1e-12:
            duration=min(dt,self.remaining)
            if self.moving:
                position,self.travel_velocity=super().advance(position,self.travel_velocity,duration,circles)
            dt-=duration
            self.remaining-=duration
            if self.remaining <= 1e-12:
                self.moving=not self.moving
                phase='go' if self.moving else 'stop'
                self.remaining=self.phase_rng.uniform(getattr(self.settings,phase+'_min'),getattr(self.settings,phase+'_max'))
        return position,self.travel_velocity.copy() if self.moving else np.zeros(2)


MOTION_CONTROLLERS={'bounce':BounceMotion, 'go-stop':GoStopMotion}


class DynamicWorld:
    def __init__(self, model, scenario):
        self.model,self.scenario=model,scenario
        self.view=WorldView()
        self.objects=()
        if scenario is not None and scenario.dynamics.count:
            from ..scenarios.dynamic import dynamic_objects, movement_region
            self.objects=dynamic_objects(scenario)
            self.region=movement_region(scenario)
            if self.region.is_empty:
                raise ValueError('No free movement region for dynamic obstacles.')
        self.ids=[model.body(f'dynamic_obstacle_{i}').id for i in range(len(self.objects))]
        self.mocaps=[int(model.body_mocapid[index]) for index in self.ids]
        self.motion=[]
        self.velocities=[]

    def attach(self, context):
        if context is None:
            return None
        from ..experiments.controllers import ControllerContext
        if not isinstance(context,ControllerContext):
            if self.objects:
                raise ValueError('Dynamic scenes require ControllerContext so current obstacle observations can be supplied.')
            return context
        scenario=context.scenario
        if self.objects:
            scenario=self.scenario
            from ..scenarios.dynamic import DynamicObstacleSettings
            # Map data remains available; agent policy settings do not enter the
            # robot controller's scenario context.
            scenario=replace(scenario,dynamics=DynamicObstacleSettings(),dynamic_objects=None)
        return replace(context,scenario=scenario,world=self.view)

    def reset(self,data):
        self._last_contact_time=float(data.time)
        self.motion=[];self.velocities=[]
        for i,obj in enumerate(self.objects):
            settings=self.scenario.dynamics
            from ..scenarios.dynamic import obstacle_controller
            factory=MOTION_CONTROLLERS[obstacle_controller(settings,obj)]
            self.motion.append(factory(settings,self.region,i))
            self.velocities.append(np.array([math.cos(obj.heading),math.sin(obj.heading)])*obj.speed)
            data.mocap_pos[self.mocaps[i]]=[obj.x,obj.y,obj.height/2]
            data.mocap_quat[self.mocaps[i]]=[math.cos(obj.heading/2),0,0,math.sin(obj.heading/2)]
        self.publish(data,refresh=True)

    def advance(self,data):
        if not self.objects:
            return
        settings=self.scenario.dynamics if self.objects else None
        positions=[data.mocap_pos[index,:2].copy() for index in self.mocaps]
        for i,obj in enumerate(self.objects):
            circles=[(position,2*obj.radius+settings.clearance) for j,position in enumerate(positions) if j!=i]
            positions[i],self.velocities[i]=self.motion[i].advance(positions[i],self.velocities[i],self.model.opt.timestep,circles)
            data.mocap_pos[self.mocaps[i],:2]=positions[i]
            direction=self.velocities[i]
            if np.linalg.norm(direction)<1e-12:
                direction=self.motion[i].travel_velocity
            heading=math.atan2(direction[1],direction[0])
            data.mocap_quat[self.mocaps[i]]=[math.cos(heading/2),0,0,math.sin(heading/2)]

    def _respond_to_robot_contacts(self,data):
        """Reflect only at actual robot contacts, with no protective radius."""
        if float(data.time)<=self._last_contact_time:
            return
        self._last_contact_time=float(data.time)
        roots={int(self.model.body_rootid[self.model.jnt_bodyid[j]]) for j in range(self.model.njnt)}-{0}
        agents={body:i for i,body in enumerate(self.ids)}
        reflected=set()
        for contact in data.contact[:data.ncon]:
            if contact.dist>0 or contact.geom1<0 or contact.geom2<0:
                continue
            a,b=int(contact.geom1),int(contact.geom2)
            ba,bb=int(self.model.geom_bodyid[a]),int(self.model.geom_bodyid[b])
            if ba in agents and int(self.model.body_rootid[bb]) in roots:
                index=agents[ba]
                normal=-np.asarray(contact.frame[:2],dtype=float)
            elif bb in agents and int(self.model.body_rootid[ba]) in roots:
                index=agents[bb]
                normal=np.asarray(contact.frame[:2],dtype=float)
            else:
                continue
            if index in reflected or np.linalg.norm(normal)<1e-8:
                continue
            normal=normal/np.linalg.norm(normal)
            velocity=self.velocities[index]
            # A stopped agent remains stopped even if the robot touches it.
            if np.dot(velocity,normal)>=-1e-10:
                continue
            policy=self.motion[index]
            velocity=reflect_velocity(velocity,normal,self.scenario.dynamics,policy.rng)
            self.velocities[index]=velocity
            if isinstance(policy,GoStopMotion):
                policy.travel_velocity=velocity.copy()
            policy.bounces+=1
            reflected.add(index)
            heading=math.atan2(velocity[1],velocity[0])
            data.mocap_quat[self.mocaps[index]]=[math.cos(heading/2),0,0,math.sin(heading/2)]
        return bool(reflected)

    def publish(self,data,*,refresh=False):
        if self.objects and refresh:
            import mujoco
            mujoco.mj_forward(self.model,data)
            if self._respond_to_robot_contacts(data):
                mujoco.mj_forward(self.model,data)
        states=tuple(DynamicObstacleState(f'dynamic_{i}',tuple(map(float,data.xpos[body])),
            tuple(map(float,data.xquat[body])),(*map(float,self.velocities[i]),0.),obj.radius,obj.height)
            for i,(body,obj) in enumerate(zip(self.ids,self.objects)))
        self.view._publish(SimulationObservation(float(data.time),states))
