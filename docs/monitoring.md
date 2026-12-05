# Runtime monitoring and telemetry

Managed CLI, GUI, and library simulations share one monitor. The MuJoCo viewer
shows robot telemetry and outcomes; the editor updates live at approximately 10 Hz,
including individual dynamic obstacles. CLI output refreshes about once per second
and prints final measurements. No files or scenario archives are saved automatically.
Standalone Full ZIP scripts own their physics loops and do not use this monitor.

Measurements update every physics step:

- Collision events: one event when contact with an external body starts; continuing
  contact is counted once, and recontact after separation starts another event.
  Separate static world geoms count separately. Internal robot contacts are excluded.
  Plane/heightfield surfaces and geoms whose names contain `floor` or `ground` are
  excluded as supporting terrain. This convention fits the generated environments;
  custom assets must use compatible names. It does not classify arbitrary geometry
  or infer which contacts are dangerous.
- Goal reached: the robot root enters a 0.25 m planar circle around the generated
  route's final endpoint. First arrival time is retained, including when it is zero.
  Missing goals, imported scenes, and closed-loop layouts report unavailable;
  unreached goals have no arrival time. Arrival does not stop simulation and does
  not erase earlier collisions.
- Time: elapsed simulation seconds, independent of wall time and playback speed.
- Robot and dynamic obstacle telemetry: world x/y in metres, alpha (yaw) in radians
  counterclockwise from +X, planar speed in m/s, planar acceleration magnitude in
  m/s² from successive velocity samples. Initial acceleration is unavailable.
  Kinematic stop/start/bounce transitions can produce large accelerations; these
  values are discrete measurements, not a smooth physical motion model.

The robot root is inferred when there is exactly one articulated root tree.
With multiple or no articulated robots, robot telemetry/collisions/goal are
unavailable (the collision count is `None`). There is no automatic per-robot
selection yet. Telemetry is simulator ground truth, not a sensor estimate.

## CLI and TOML

Monitoring is automatic. Runs continue until you stop them or close the viewer;
there is no built-in simulation-time limit. Goal arrival is recorded without
stopping physics. Final status is `closed`, `interrupted`, or `error`.
Force-killing the worker may prevent its final report.

## Library

```python
import navprobe

with navprobe.open_simulation("examples/tiago.toml") as session:
    for _ in range(100):  # The calling application decides how long to run.
        session.step(100)
        measurements = session.monitoring  # immutable latest snapshot
        print(measurements.robot, measurements.collision_count)
results = session.results  # retained after closing
```

`session.monitoring.collided` reports whether any collision event occurred (or
`None` when robot contact monitoring is unavailable).

`session.reset()` clears counts, arrival, elapsed time, and acceleration history.
`run_experiment(config, monitoring_callback=callback)` calls the callback with
snapshots about 10 times per wall-clock second and once on termination, and returns
the final `MonitoringSnapshot` for managed viewer runs. Callback code executes in
the simulation thread. Results are current aggregate measurements, not a history.

Dynamic agents no longer bounce off an inflated protective boundary around the
robot. Their robot-facing bounce uses actual physical contact; those contacts
count regardless of fault. A new strike after separation counts again.

The viewer/GUI/CLI show requested and achieved playback speed. The achieved rate
is sampled from simulation-time progress per wall-clock second. Physics/controller
work can prevent reaching the requested multiplier. Change GUI playback speed
then restart to apply it; the setting does not modify an already running worker.

An abnormal worker exit is reported with its exit code, crash status, and last
received monitoring values. Captured stderr may include window-system startup
warnings that do not explain the exit itself.
