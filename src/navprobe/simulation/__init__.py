"""Load robot assets in place and add connected track geometry."""

from pathlib import Path
import time

from ..scenarios import Scenario


def example_robot(name="simple_robot"):
    from ..assets import EXAMPLES
    for example in EXAMPLES:
        if example.key == name:
            return example.path
    raise ValueError(f"Unknown example robot: {name}")


def load_scene(scene_path):
    """Load a complete scene in place, preserving includes, assets and settings."""
    import mujoco

    path = Path(scene_path).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"Scene XML does not exist: {path}")
    return mujoco.MjModel.from_xml_path(str(path))


def build_model(robot_path, scenario: Scenario, *, pipeline=None):
    import mujoco

    path = Path(robot_path).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"Robot XML does not exist: {path}")
    # Loading from the original location preserves relative includes and assets.
    spec = mujoco.MjSpec.from_file(str(path))
    from .generation import GenerationPipeline
    (pipeline or GenerationPipeline()).build(spec, scenario)
    model = spec.compile()
    from ..assets import example_for_path
    example = example_for_path(path)
    if example is not None and any(example.spawn):
        from ..experiments.controllers import place_robot
        place_robot(model, example.spawn)
    return model


def run(model, scenario=None, *, auto_follow=False, robot_path=None, controller=None, context=None,
        navigation="auto", grid_resolution=.25, navigation_clearance=None, simulation_speed=1.0,
        close_controller=True, monitoring_callback=None):
    import mujoco
    import mujoco.viewer
    import math

    if not math.isfinite(simulation_speed) or not .1 <= simulation_speed <= 20:
        raise ValueError("Simulation speed must be between 0.1 and 20 times real time.")

    if auto_follow and scenario is None:
        raise ValueError("Automatic line following requires a generated scenario.")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    from ..experiments.controllers import BundledController, ControllerContext
    if auto_follow:
        if controller is not None:
            raise ValueError("Choose either a packaged controller or the built-in controller.")
        path = Path(robot_path or example_robot())
        controller = BundledController(path, mode=navigation, resolution=grid_resolution, clearance=navigation_clearance)
        context = ControllerContext(path.parent, {}, scenario, tuple(scenario.points()), None)
    from .dynamic import DynamicWorld
    world = DynamicWorld(model, scenario)
    context = world.attach(context)
    world.reset(data)
    managed = context is not None and controller is not None
    from dataclasses import replace
    from ..monitoring import RuntimeMonitor, format_monitoring
    monitor=RuntimeMonitor(model,scenario)
    previous_time = float(data.time)
    try:
        if managed:
            controller.reset(model, data, context)
            mujoco.mj_forward(model, data)
        mujoco.mj_forward(model,data)
        monitor.reset(data,world.view.observation)
        last_report=-float("inf")
        with mujoco.viewer.launch_passive(model, data) as viewer:
            active_follower = getattr(controller, "follower", controller)
            planned = getattr(active_follower, "plan", None)
            if planned is not None:
                from ..navigation import PlannedRoute, draw_route
                if isinstance(planned, PlannedRoute):
                    draw_route(viewer.user_scn, planned)
            if scenario is not None:
                from ..scenarios import DungeonScenario, MazeScenario
                from ..scenarios.dungeon import dungeon_layout
                if isinstance(scenario, (DungeonScenario, MazeScenario)):
                    x0,y0,x1,y1 = dungeon_layout(scenario).bounds
                    xs,ys = (x0,x1),(y0,y1)
                else:
                    xs, ys = zip(*scenario.points())
                viewer.cam.lookat[:] = [(min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, 0]
                viewer.cam.distance = max(max(xs) - min(xs), max(ys) - min(ys), scenario.width) * 1.6 + 1
                viewer.cam.elevation = -80 if scenario.terrain.mode != "flat" else -65
            else:
                mujoco.mjv_defaultFreeCamera(model, viewer.cam)
            last_sync = -math.inf
            next_step=time.monotonic()
            rate_wall=next_step
            rate_sim=float(data.time)
            achieved_speed=None
            while viewer.is_running():
                if data.time < previous_time:
                    world.reset(data)
                    monitor.reset(data,world.view.observation)
                    last_report=-float("inf")
                    next_step=time.monotonic()
                    rate_wall=next_step
                    rate_sim=float(data.time)
                    achieved_speed=None
                world.publish(data, refresh=bool(world.objects))
                if controller is not None:
                    if managed:
                        if data.time < previous_time:
                            controller.reset(model, data, context)
                            mujoco.mj_forward(model, data)
                        controller.step(model, data, context)
                    else:
                        controller.update(data)
                world.advance(data)
                mujoco.mj_step(model, data)
                world.publish(data, refresh=True)
                if not world.objects:
                    mujoco.mj_forward(model,data)
                snapshot=monitor.update(data,world.view.observation)
                previous_time = float(data.time)
                now = time.monotonic()
                if now-last_report>=.1:
                    if now-rate_wall>=.1:
                        achieved_speed=(float(data.time)-rate_sim)/(now-rate_wall)
                        rate_wall,rate_sim=now,float(data.time)
                    monitor.snapshot=replace(snapshot,requested_speed=simulation_speed,achieved_speed=achieved_speed)
                    snapshot=monitor.snapshot
                    if hasattr(viewer,'set_texts'):
                        viewer.set_texts((None,None,"NavProbe",format_monitoring(snapshot)))
                    if monitoring_callback:
                        monitoring_callback(snapshot)
                    last_report=now
                if now - last_sync >= 1/60:
                    viewer.sync()
                    last_sync = now
                # Controller updates and physics retain their original timestep.
                next_step+=model.opt.timestep/simulation_speed
                delay=next_step-time.monotonic()
                if delay>0:
                    time.sleep(delay)
                elif delay<-.1:
                    # Drop scheduling debt after a slow frame; never skip physics.
                    next_step=time.monotonic()
    except (KeyboardInterrupt,SystemExit):
        monitor.finish('interrupted')
        raise
    except BaseException:
        monitor.finish('error')
        raise
    finally:
        if monitor.snapshot is not None:
            monitor.snapshot=replace(monitor.snapshot,requested_speed=simulation_speed,achieved_speed=achieved_speed if 'achieved_speed' in locals() else None)
            if monitor.status=='running':
                monitor.finish('closed')
            if monitoring_callback:
                monitoring_callback(monitor.snapshot)
        if managed and close_controller:
            controller.close()
    return monitor.snapshot


__all__ = ['build_model', 'example_robot', 'load_scene', 'run']
