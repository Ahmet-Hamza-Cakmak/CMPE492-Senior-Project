"""Concrete cylindrical agents and Scenic initial placement, independent of motion."""
from dataclasses import dataclass
from functools import lru_cache
import math
from pathlib import Path
import random

from shapely.geometry import Point
from shapely.ops import unary_union
from .objects import positive


@dataclass(frozen=True)
class DynamicObstacleSettings:
    count: int = 0
    seed: int = 42
    motion_seed: int = 42
    controller: str = 'bounce'
    radius: float = .25
    height: float = .5
    clearance: float = .1
    speed: float = .35
    min_speed: float = .1
    max_speed: float = .8
    angle_jitter: float = .1
    speed_jitter: float = .1
    go_min: float = 1.
    go_max: float = 4.
    stop_min: float = .5
    stop_max: float = 2.

    def __post_init__(self):
        if type(self.count) is not int or not 0 <= self.count <= 30:
            raise ValueError('Dynamic obstacle count must be an integer from 0 to 30.')
        for name in ('seed','motion_seed'):
            if type(getattr(self,name)) is not int or not 0 <= getattr(self,name) <= 2147483647:
                raise ValueError(f'Dynamic {name} must be an integer from 0 to 2147483647.')
        if self.controller not in ('bounce', 'go-stop', 'mixed'):
            raise ValueError('Supported dynamic controllers: bounce, go-stop, mixed.')
        for phase in ('go', 'stop'):
            low, high = getattr(self, phase+'_min'), getattr(self, phase+'_max')
            positive(low, phase+' minimum duration')
            positive(high, phase+' maximum duration')
            if low > high:
                raise ValueError(phase+' minimum duration must not exceed maximum duration.')
        for name in ('radius','height','speed','min_speed','max_speed'):
            positive(getattr(self,name),f'Dynamic {name}')
        positive(self.clearance,'Dynamic clearance',zero=True)
        for name in ('angle_jitter','speed_jitter'):
            positive(getattr(self,name),f'Dynamic {name}',zero=True)
            if getattr(self,name) > .5:
                raise ValueError('Bounce variation fractions must be between 0 and 0.5 (0.1 = 10%).')
        if self.radius > 2 or self.height > 3 or self.clearance > 2 or not self.min_speed <= self.speed <= self.max_speed <= 3:
            raise ValueError('Require dynamic radius <= 2 m, height <= 3 m, clearance <= 2 m, and 0 < min_speed <= speed <= max_speed <= 3 m/s.')


@dataclass(frozen=True)
class DynamicObstacle:
    x: float
    y: float
    radius: float
    height: float
    heading: float  # radians, counterclockwise from world +X
    speed: float
    controller: str | None = None  # None preserves older frozen records.

    def __post_init__(self):
        if self.controller not in (None, 'bounce', 'go-stop'):
            raise ValueError('Obstacle controller must be bounce or go-stop.')
        for name in ('x','y','heading'):
            value=getattr(self,name)
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
                raise ValueError(f'Dynamic {name} must be finite.')
        for name in ('radius','height','speed'):
            positive(getattr(self,name),f'Dynamic {name}')

    def footprint(self):
        return Point(self.x,self.y).buffer(self.radius,quad_segs=24)


def obstacle_controller(settings, obj):
    """Resolve old single-policy records and frozen per-agent assignments."""
    controller = obj.controller or settings.controller
    if controller not in ('bounce', 'go-stop'):
        raise ValueError('Mixed scenarios require a concrete controller for each obstacle.')
    if settings.controller != 'mixed' and controller != settings.controller:
        raise ValueError('Obstacle controller does not match scenario settings.')
    return controller


def movement_region(scenario):
    from .spatial import placement_geometry
    from .population import static_objects
    settings=scenario.dynamics
    region=placement_geometry(scenario).floor.buffer(-settings.radius-settings.clearance)
    fixed=static_objects(scenario)
    if fixed:
        region=region.difference(unary_union([obj.footprint() for obj in fixed]).buffer(settings.radius+settings.clearance))
    return region


def placement_region(scenario):
    from .spatial import placement_geometry
    settings=scenario.dynamics
    keepout=scenario.objects.robot_radius+settings.radius+settings.clearance+.2
    protected=unary_union([Point(point).buffer(keepout) for point in placement_geometry(scenario).anchors])
    return movement_region(scenario).difference(protected)


def validate_dynamic(scenario, objects):
    from .population import static_objects
    settings=scenario.dynamics
    if not isinstance(objects,tuple) or len(objects)!=settings.count or not all(isinstance(obj,DynamicObstacle) for obj in objects):
        raise ValueError('Dynamic placements must be a tuple matching the configured count.')
    if scenario.objects.count and scenario.static_objects is None:
        raise ValueError('Saved dynamic placements require concrete static placements first.')
    region=placement_region(scenario)
    for i,obj in enumerate(objects):
        obstacle_controller(settings,obj)
        if not math.isclose(obj.radius,settings.radius) or not math.isclose(obj.height,settings.height) or not settings.min_speed <= obj.speed <= settings.max_speed:
            raise ValueError('Dynamic dimensions/speed do not match their settings.')
        if not region.buffer(1e-8).covers(Point(obj.x,obj.y)):
            raise ValueError('Dynamic obstacle starts outside free space or too close to a mission endpoint.')
        if any(math.hypot(obj.x-other.x,obj.y-other.y)<obj.radius+other.radius+settings.clearance-1e-8 for other in objects[:i]):
            raise ValueError('Dynamic obstacles overlap or violate initial clearance.')
    return objects


def _records(objects,settings):
    return tuple(DynamicObstacle(float(obj.position.x),float(obj.position.y),settings.radius,settings.height,float(obj.travelAngle),settings.speed,str(obj.motionType)) for obj in objects)


@lru_cache(maxsize=32)
def _sample(scenario):
    try:
        import scenic
        import numpy as np
        from scenic.core.regions import PolygonalRegion
    except ImportError as exc:
        raise ValueError('Dynamic obstacle placement requires Scenic: install navprobe[scenic].') from exc
    from .scenic_adapter import _SAMPLING_LOCK
    region=placement_region(scenario)
    settings=scenario.dynamics
    if region.is_empty or region.area < settings.count*math.pi*settings.radius**2:
        raise ValueError('Not enough dynamic placement space; enlarge the layout or reduce count/radius/clearance.')
    def acceptable(objects):
        try:
            validate_dynamic(scenario,_records(objects,settings))
            return True
        except ValueError:
            return False
    with _SAMPLING_LOCK:
        python_state,numpy_state=random.getstate(),np.random.get_state()
        try:
            random.seed(settings.seed);np.random.seed(settings.seed)
            spec=scenic.scenarioFromFile(str(Path(__file__).with_name('scenic')/'dynamic_obstacles.scenic'),params=dict(
                placement_region=PolygonalRegion(polygon=region),object_count=settings.count,
                radius=settings.radius,object_height=settings.height,gap=settings.clearance,acceptable=acceptable,motion_type=settings.controller))
            scene,_=spec.generate(maxIterations=2000)
            return validate_dynamic(scenario,_records(scene.objects,settings))
        except Exception as exc:
            raise ValueError(f'Scenic could not place dynamic obstacles: {exc}. Reduce count/radius or enlarge the layout.') from exc
        finally:
            random.setstate(python_state);np.random.set_state(numpy_state)


def dynamic_objects(scenario):
    if scenario.dynamics.count and scenario.static_objects is None and scenario.objects.count:
        from dataclasses import replace
        from .population import static_objects
        scenario=replace(scenario,static_objects=static_objects(scenario))
    if scenario.dynamic_objects is not None:
        return validate_dynamic(scenario,scenario.dynamic_objects)
    return _sample(scenario) if scenario.dynamics.count else ()
