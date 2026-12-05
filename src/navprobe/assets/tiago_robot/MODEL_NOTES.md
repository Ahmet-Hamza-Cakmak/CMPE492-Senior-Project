# TIAGo base with range sensors

Bundled from the local Robotics `Term_Project/labs434/robots/pal_tiago_base`
model, whose model-specific licence is Apache-2.0. Upstream repository:
https://github.com/bouncmpe/labs434/tree/main/robots/pal_tiago_base

The supplied `tiago.xml` is installed as `robot.xml`. Its meshes, texture,
collision geometry, suspension, velocity actuators, and sensors are retained.
All required assets are bundled; no external Robotics checkout is needed.
`LICENSE` and `UPSTREAM_README.md` retain the model's licence information.

Sensors exposed under their original unprefixed names:

- `laser00`–`laser18`: 19 forward-facing planar rangefinder rays, 10 degree
  spacing over approximately 180 degrees, 10 m cutoff.
- `sonar_left`, `sonar_back`, `sonar_right`: individual rangefinder rays,
  4 m cutoff. These approximate sonar distances; they do not model an acoustic
  cone, radar, measurement noise, or sensor hardware electronics.
- `imu_accel`, `imu_gyro`, `imu_quat`: acceleration, angular velocity, and
  orientation. The bundled navigator uses exact simulator pose and wheel
  velocities, not IMU-based localisation.

`controller.py` is a NavProbe implementation of the term project's A* + DWA
control approach adapted to generated continuous maps. The course project's
GPL-licensed Python modules are not vendored. Global A* uses NavProbe's known
static geometry; local DWA uses current laser/sonar hits and static free space.
Range hits are treated as stationary until the next update. This controller is
reactive and can stop or get stuck; it does not predict agent intentions or
provide a general collision-avoidance guarantee. Dynamic-agent generation is
not added by this robot integration.

Automatic control supports flat generated corridors, loops, dungeons, and
mazes. `auto` selects `dwa`; explicit `line`/`astar` are not TIAGo controller
modes. Commands are selected at 10 Hz and applied at the physics timestep,
with a 0.4 m/s target-speed limit. Open tasks finish within 0.25 m of the goal;
closed layouts repeat laps. The global planner uses at least the inferred
footprint plus a tracking margin. Start with 2 m passages, or wider with boxes.
