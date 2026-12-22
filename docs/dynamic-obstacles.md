# Dynamic obstacles

[Documentation index](README.md) · [TOML configuration](configuration.md)

NavProbe supports cylindrical moving obstacles on **flat**
corridors, loops, dungeons, and mazes. The selectable controllers are `bounce`, `go-stop`, and `mixed`. Other policies can be added through the simulator-side motion registry;
robot controllers do not execute or receive obstacle policy objects.

## Run the example

```bash
navprobe run --config examples/dynamic-bounce.toml
```

The [example](../examples/dynamic-bounce.toml) selects TIAGo, global A* with local
sensor DWA, and four moving cylinders. Use the current source version for the
features described here; see [installation](installation.md). Existing simple/Google controllers
can also be tested, but they do not gain reactive obstacle avoidance by adding
moving objects. A robot failing its task remains a test outcome.

In the GUI, expand **Dynamic obstacles** in the Scenario panel and configure
**Moving cylinders** and **Movement type**, or optionally load the same TOML file.
The section heading shows the count even when collapsed. Collapsing keeps the
obstacles active; set **Moving cylinders** to **0** to disable them. Preview shows initial
positions and heading marks; it is not an animation. Restart to apply changes.

```toml
version = 1
[scenario]
corridor = [[8.0, 0.0]]
width = 3.0
static_objects = 0
dynamic_objects = 2
dynamic_controller = "bounce"
dynamic_seed = 7
motion_seed = 11
dynamic_radius = 0.25
dynamic_height = 0.5
dynamic_clearance = 0.1
dynamic_speed = 0.35
dynamic_min_speed = 0.1
dynamic_max_speed = 0.8
bounce_angle_jitter = 0.1
bounce_speed_jitter = 0.1
[run]
robot = "tiago_robot"
navigation = "dwa"
```

All lengths are metres and speeds m/s. Count is 0–30, radius >0 and <=2,
height >0 and <=3, clearance 0–2, and seeds are integers 0–2147483647. Require
`0 < dynamic_min_speed <= dynamic_speed <= dynamic_max_speed <= 3`.
Both jitter fractions allow 0–0.5. The GUI presents jitter as percentages:
**10** there is **0.1** in TOML/library calls. Equivalent CLI overrides use
`--dynamic-objects`, `--dynamic-speed`, `--motion-seed`, etc.; see `run --help`.

## Generation and motion responsibilities

1. Procedural generation fixes terrain and walls.
2. Scenic samples any static boxes; these become concrete placements.
3. A separate Scenic specification samples moving-cylinder centres and travel
   headings, using free regions derived from the fixed layout and boxes. It
   reserves mission endpoints and separates agents. Moving obstacles may temporarily
   block the route; their starting positions are not a solvability constraint. Sampling is bounded at 2,000 attempts.
4. The scene builder creates collidable MuJoCo mocap bodies. The managed runtime
   moves them at the physics timestep using simulation time.

Scenic is required to sample new positions; frozen JSON placements can reload
without Scenic. The placement constraints are conservative. Enlarge the map,
reduce count/radius/clearance, or change the placement seed if sampling fails.
Static-map validation and global planning exclude moving obstacles. This allows
temporary blockages, but does not guarantee eventual arrival: a moving obstacle
may repeatedly obstruct a narrow passage. Global-planner path errors concern the
walls/static boxes at its navigation clearance, which can exceed the radius used
for generation. Widen passages or reduce/reposition static boxes when these fail.

Agents move along straight segments and reflect at wall or static-obstacle
boundaries, with swept separation checks against other cylinders. Robot
interactions use actual MuJoCo contacts, without a protective robot-radius buffer:
obstacles can strike the robot, and incoming movement reflects about the contact
normal. These contacts count regardless of who moved into whom. A paused go-stop
agent stays paused when touched. Swept wall paths handle thin/angled walls and
circular rooms. Robot contact detection runs at physics-step resolution; use a
suitably small timestep for small objects or high speeds. The motion is still
**kinematically prescribed**, not a fully physical restitution/momentum model.

For a bounce, the ideal outgoing direction is the reflection about the boundary
normal. Its signed angle relative to the inward normal is multiplied by a
uniform factor between `1-angle_jitter` and `1+angle_jitter`. Thus 0.1 allows
up to +/-10% relative angle variation, not a fixed 10-degree turn. A head-on
reflection has zero incidence angle and hence zero angular variation. Grazing
angles are clamped to remain directed into free space. Incoming speed is
multiplied by an independent factor in `1 +/- speed_jitter`, then clamped to
the configured minimum and maximum so successive bounces cannot grow unbounded.
There can be up to eight collision responses in one timestep; motion remaining
in a pathological corner is deferred rather than stepping outside the boundary.

`dynamic_seed` controls initial positions/headings; `motion_seed` controls local,
per-agent bounce RNGs. Neither modifies Python's global random stream. Reset
restores initial agent poses and motion RNG state. Changing only motion settings
retains frozen initial placements. Results are repeatable under the same
configuration and software; identical trajectories across arbitrary versions
are not promised.

## Live information for robot controllers

```python
class Controller:
    def reset(self, model, data, context):
        self.initial = context.observation

    def step(self, model, data, context):
        observation = context.observation
        for agent in observation.dynamic_obstacles:
            # Metres, world XYZ; quaternion w,x,y,z; velocity in world m/s.
            print(observation.time, agent.id, agent.position, agent.velocity)
        # Compute your own actuator commands here.

    def close(self):
        pass
```

The framework publishes **all agents' current states**, regardless of visibility
or range, before each managed controller update. This is known-world information,
not sensor-only perception. `SimulationObservation` and `DynamicObstacleState`
are immutable snapshots with simulation timestamps, stable IDs, position,
orientation, velocity, radius, and height. No agent controllers, RNGs, private
settings, or future trajectories are included. The controller's scenario context
retains map data but removes dynamic placement/policy configuration. Raw MuJoCo
access remains available as before; this is an API convention, not a sandbox.

```python
from navprobe import open_simulation

with open_simulation("examples/dynamic-bounce.toml") as session:
    session.step(100)
    print(session.observation.dynamic_obstacles)
```

Python-native and managed ZIP controllers get the same `context.observation`.
A custom context for a dynamic scene must be a `ControllerContext`. Standalone
Full ZIP scripts own their loops and do not automatically receive this service.

Saving JSON explicitly retains initial placements and motion settings, not a
trajectory recording. XML export contains the cylinders' initial poses only:
opening that XML alone does not start bounce controllers. Run the TOML/JSON
scenario through the managed services for motion. Outcome monitoring and test
campaign automation are separate features and are not added here.

## Random go-and-stop movement

Choose `dynamic_controller = "go-stop"` in `[scenario]` to create green cylinders
(in both the GUI preview and simulation). The GUI offers **Go and stop randomly
(green)**. The default remains continuous `bounce` (red).

```toml
[scenario]
dynamic_objects = 3
dynamic_controller = "go-stop"
dynamic_go_min = 1.0
dynamic_go_max = 4.0
dynamic_stop_min = 0.5
dynamic_stop_max = 2.0
```

Add these settings to a version-1 experiment file with your layout and robot.
Each phase duration is independently sampled uniformly from its configured range
at runtime, in simulation seconds. All bounds must be finite and positive, with
minimum <= maximum; equal bounds give a fixed duration. Agents start moving,
stop with zero reported velocity, and resume their previous direction and speed.
While moving they use the existing wall/body bounce rules and variations.
`motion_seed` controls repeatable timing and bounces; reset restarts the sequence.
Pauses keep the obstacle physically present. Exported XML alone has no motion policy.

CLI overrides use `--dynamic-controller go-stop`, `--dynamic-go-min`,
`--dynamic-go-max`, `--dynamic-stop-min`, and `--dynamic-stop-max`.
The Python `ScenarioOptions` fields use the same names with underscores.
Scenic samples initial geometry; the managed runtime samples movement timing.

## Mixing movement types

Select **Random mix (50% bounce / 50% go-stop)** in the GUI, or set
`dynamic_controller = "mixed"` in `[scenario]`. Specify only `dynamic_objects`
for the total count. Scenic independently samples each obstacle's type with equal
probability; the red/green counts are not fixed and either type may be absent.
The placement seed (`dynamic_seed`) controls the assignments and initial geometry;
`motion_seed` controls runtime bounces and move/pause durations. Each assigned type
is stored with its concrete obstacle record, so loading a saved scenario and
resetting a run preserve the mixture. Changing controller selection regenerates
initial obstacles. Existing single-type choices and the `bounce` default remain.

```bash
navprobe run --config examples/dynamic-mixed.toml
```

Library calls use `dynamic_controller="mixed"`; the CLI override is
`--dynamic-controller mixed`. Both policies run together in the managed simulator,
and the preview and simulator color each obstacle according to its own policy.
