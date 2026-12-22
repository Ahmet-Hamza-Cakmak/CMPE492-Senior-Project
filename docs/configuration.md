# TOML experiment configuration

[Documentation index](README.md) · [Python API](api.md)

TOML is the default way to configure generation and simulation in the current
GitHub implementation. To use the latest features, install from source using
the [installation guide](installation.md); PyPI releases follow their release tags.

The CLI requires `--config FILE.toml` for `generate`, `scenario`, `preview`, and
`run`, including inside the interactive prompt. `list`, `validate`, and `--gui`
do not require a file. Existing Python options/dataclass calls remain supported.
The GUI can be configured entirely through widgets; **Load TOML configuration…**
is optional and fills the same settings without starting a run or saving files.
The GUI selects the bundled controller and navigation automatically from the
robot and scenario; there is no separate controller selector. Omit `navigation`
or use `navigation = "auto"` for files intended for GUI editing. An explicit
`"astar"`, `"dwa"`, or `"line"` value is accepted if it matches automatic selection
for that robot and scenario. A differing override reports an error before the
editor changes; use the CLI or Python API to keep that override.

## Start with one file

Save this as `experiment.toml` (or copy [the example](../examples/experiment.toml)):

```toml
version = 1

[scenario]
maze = true
maze_algorithm = "prim"
maze_rows = 4
maze_columns = 4
cell_size = 3.0   # metres
width = 2.0       # metres
layout_seed = 7
static_objects = 0

[run]
robot = "simple_robot"
navigation = "astar"
simulation_speed = 2.0  # playback multiplier, 0.1–20

[output]
xml = "scene.xml"
json = "scenario.json"
```

```bash
navprobe validate experiment.toml
navprobe generate --config experiment.toml
navprobe scenario --config experiment.toml
navprobe run --config experiment.toml
navprobe preview --config experiment.toml
```

`generate` writes environment-only XML, `scenario` explicitly exports JSON,
`run` starts the robot simulation, and `preview` opens the geometry preview.
The latter two need a desktop display. XML and JSON destinations must be new
files with existing parent directories; existing files are never overwritten.
Without an XML destination, `generate` uses `scene.xml` in the working directory.
Without JSON output or saving, `scenario` prints the configured scenario.
`run` ignores output destinations; no automatic scenario archive is created.

For the built-in sensor-equipped TIAGo base, use
[examples/tiago.toml](../examples/tiago.toml): `robot = "tiago_robot"` and
`navigation = "dwa"` (or `"auto"`). It uses global A* on the known static map
and reactive laser/sonar DWA control on flat ground. Start with 2 m passages.

## Python library

```python
from navprobe import load_config, create_scenario, generate_environment, open_simulation

config = load_config("experiment.toml")
preset = create_scenario(config)
generate_environment(config)  # explicit XML export to the configured destination
with open_simulation(config) as session:
    session.step(1000)
    print(session.data.time)
```

The same services accept the TOML path directly, e.g.
`create_scenario("experiment.toml")` and `open_simulation("experiment.toml")`.
`prepare_run`, `run_experiment`, and `start_simulation` also accept paths or loaded
`ExperimentConfig` objects. Use `export_scenario(preset, config.json_output)` to
explicitly export JSON; `create_scenario` does not write files. An explicit
`generate_environment(config, "different.xml")` destination takes precedence.
Existing `ScenarioOptions`, `RunOptions`, prepared requests, and keyword calls
remain available; library keyword overrides take precedence over file settings.

`load_config` returns an immutable `ExperimentConfig` with `scenario_options`,
`run_options`, `xml_output`, `json_output`, and `save`. It parses and checks the
schema without sampling Scenic or executing controllers. Normal service
preparation checks parameter ranges and layout/controller compatibility.
`validate FILE.toml` checks only the TOML syntax/schema, not successful sampling,
external assets, physical feasibility, or run preparation.

## Version 1 schema

Only `version = 1` and the optional tables `[scenario]`, `[run]`, and `[output]`
are accepted. Names use underscores, matching Python option fields. Unknown
keys, invalid types, non-finite numbers, conflicting sources, and malformed
TOML produce errors. Runtime outcome monitoring settings are not available in this schema yet.
Bouncing dynamic obstacles are supported on flat layouts; see
[dynamic obstacle settings and controller observations](dynamic-obstacles.md). A minimal file containing just `version = 1` selects the
standard defaults (a straight corridor and the simple robot for execution).

| Table | Supported settings |
| --- | --- |
| `scenario`: source | Exactly one of `maze`, `dungeon`, `loop`, `corridor`, `preset`, `scenario` (saved JSON path), or `scenic` (trusted file path); omit all for the default corridor |
| `scenario`: maze | `maze_algorithm`, `maze_rows`, `maze_columns`, `cell_size`, `newest_probability`, `loop_fraction` |
| `scenario`: dungeon | `map_width`, `map_height`, `rooms`, `room_min`, `room_max`, `room_shape` |
| `scenario`: layout/terrain | `width`, `line_width`, `radius`, `layout_seed`, `terrain`, `height`, `spacing`, `resolution`, `seed` |
| `scenario`: static population | `static_objects`, `object_seed`, `object_min_size`, `object_max_size`, `object_height`, `object_clearance`, `object_placement` |
| `scenario`: dynamic population | `dynamic_objects`, `dynamic_seed`, `motion_seed`, `dynamic_controller` (`bounce`, `go-stop`, or `mixed`: independent 50/50 assignment), `dynamic_go_min`, `dynamic_go_max`, `dynamic_stop_min`, `dynamic_stop_max` (positive simulation seconds; min <= max), `dynamic_radius`, `dynamic_height`, `dynamic_clearance`, `dynamic_speed`, `dynamic_min_speed`, `dynamic_max_speed`, `bounce_angle_jitter`, `bounce_speed_jitter` (fractions; 0.1 = 10%) |
| `scenario`: metadata | `name`, `description`, `library`, `scenic_seed` |
| `run`: source | `robot` (registered key or XML path), `scene` (existing complete XML), or `package` (experiment ZIP); omit all to run the simple robot |
| `run`: controls | `auto_follow`, `navigation`, `grid_resolution`, `navigation_clearance`, `simulation_speed`, `menagerie`, `run_directory` |
| Shared sizing | `robot`, `robot_radius`, `footprint_margin`, `robot_body` may appear in `scenario` or `run`, but must not be duplicated; generation uses them for sizing without adding a robot to XML |
| `output` | `xml` and `json` file paths; `save` boolean for the CLI `scenario` command to save to the preset library |

See [scenario documentation](scenarios.md) and command help for ranges and
layout-specific restrictions. Lengths are **metres**, corridor turns are
**degrees**, and playback speed is a multiplier. Integers such as row counts
must be TOML integers, not floats or strings. Use `true`/`false` for booleans.

Corridor sections are an array of `[length, turn]` pairs, with the first turn zero:

```toml
version = 1
[scenario]
corridor = [[4.0, 0.0], [3.0, 90.0]]
width = 1.2
terrain = "waves"
height = 0.02
```

TOML is configuration input, not a replacement for saved scenario JSON or
experiment ZIP manifests. JSON retains concrete sampled placements; TOML
specifies generation inputs and may sample on each preparation. Reuse a prepared
preset/request when the exact sampled scene must remain fixed.

## Paths and overrides

Every path written in TOML is relative to the TOML file's directory (absolute
paths and `~` are also accepted). This applies to inputs, custom robots, Scenic
files, preset libraries, output files, and standalone working directories.
Registered robot keys such as `simple_robot`, `google_robot`, and `tiago_robot` retain their meaning. Paths supplied
as CLI overrides or Python keyword overrides are relative to the current working
directory instead.

Explicit CLI flags override file settings, including values equal to defaults:

```bash
navprobe run --config experiment.toml --simulation-speed 1
navprobe generate --config experiment.toml --maze-rows 6 --output larger.xml
```

A source flag replaces the file's source selector; all other settings remain.
For example, changing a maze file to a loop may leave incompatible maze-only
settings and produce a validation error. Use separate files for distinct layouts.
To use older flag-based examples, create `defaults.toml` containing `version = 1`
and add `--config defaults.toml`. An example is included under `examples/`.

For imported scenes, use `[run] scene = "scene.xml"` with no generation settings.
For experiment packages, use `[run] package = "robot.zip"`; only robot-only ZIPs
accept generated scenario settings. Python execution approval is deliberately
not stored in TOML: CLI users must supply `--trust-package`, library users must
pass `trust_package=True`, and the GUI still asks for approval at launch.
Loading a file does not execute supplied code. Preparing a scenario from a
Scenic file executes that trusted Scenic specification as before.

The GUI loads scenario/run settings, not output actions. It does not automatically
save or export based on `[output]`. Values outside the GUI's representable ranges
are rejected rather than silently clamped; the CLI and library support their
documented service ranges.

Monitoring is automatic; see [measurements and telemetry](monitoring.md).

[examples/static-and-dynamic.toml](../examples/static-and-dynamic.toml) combines
six static boxes and four randomly assigned bounce/go-stop cylinders in a flat
maze, using TIAGo. Run it with
`navprobe run --config examples/static-and-dynamic.toml`, or pass the path to
`navprobe.open_simulation()` in Python. GUI import is optional.
