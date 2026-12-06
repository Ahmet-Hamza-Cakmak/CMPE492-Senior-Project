# Predictive TIAGo example

Select `tiago_predictive_robot` in the GUI robot list or set
`[run] robot = "tiago_predictive_robot"` in TOML. Use `navigation = "auto"`
or `"dwa"` on flat ground. Start with `examples/tiago-predictive.toml`:

```bash
navprobe run --config examples/tiago-predictive.toml
```

The Python API accepts the same robot key in `open_simulation`. The original
`tiago_robot` remains the reactive A* + DWA example. Both use the same
laser/sonar-equipped model and footprint checks. Use passages at least 2 m wide.

The predictive example adapts the local Robotics term project's tracker and
DWA, including reverse recovery, to generated geometry. Global routing uses
NavProbe A*, rather than the term project's tile-based PRM. Laser/sonar hits
are filtered against mapped static surfaces, clustered and associated over time
to estimate cylinder positions, velocities and radii. DWA checks future
trajectories against these estimates and mapped geometry. It never reads
obstacle controllers or true velocities.

Forecasts use constant velocity. Unlike the square-tile term project, this
adapter does not predict wall bounces. Random stops, changes in speed and
turns are corrected by subsequent sensor observations; avoidance is not
guaranteed. Tracking retains the upstream 0.35 m cylinder fitting prior and
1.5 m/s association speed bound. Different shapes/sizes or occlusion can
reduce estimation accuracy. This example is more computationally expensive
than `tiago_robot`; requested playback speed may not be achieved.

Controller: `src/navprobe/assets/tiago_predictive_robot/controller.py`.
The model reuses the original TIAGo meshes and texture without duplicating them.
