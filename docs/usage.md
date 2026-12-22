# CLI and simulation workflows

[Documentation index](README.md) · [Project README](../README.md)

CLI generation and execution require TOML configuration. The flag examples here
use `defaults.toml` containing `version = 1`; explicit flags override it.
See [TOML configuration](configuration.md) for the recommended file-based workflow.
GUI configuration remains available without a file. Mouse-wheel scrolling over
parameter dropdowns or numeric fields scrolls the page without changing values,
even when a field is focused. Click dropdowns or use typing, arrow keys, and
spinbox buttons to edit parameters.

Commands and source paths assume the repository root unless stated otherwise.

## Python access

Every existing scenario and run setting is available through `ScenarioOptions`
and `RunOptions`; the CLI and GUI use the same services. Python callers can use
`create_scenario`, `generate_environment`, `prepare_run`, and `open_simulation`
without opening an interface. See the [Python API guide](api.md) for returns,
errors, and lifecycle examples. Library-first does not require using Python:
the terminal and graphical workflows below remain available.

## Robot footprint

Generated runs now infer a circular footprint from the selected robot's initial
collision geometry plus a 0.05 m margin. Generation-only commands can opt in with
`--robot simple_robot` or a robot XML. Use `--robot-radius` for a manual final
radius, `--footprint-margin` to adjust automatic clearance, and `--robot-body`
for multi-robot models. The GUI offers the same automatic/manual choice and
shows the effective radius. See [scenario documentation](scenarios.md) for limits.

## Command-line interface

Run `navprobe` or `python -m navprobe` to enter the interactive terminal interface.
When input is redirected, the default command prints help instead of waiting for input.
Open the existing desktop editor explicitly:

```bash
navprobe --gui
# Equivalent:
python -m navprobe --gui
```

Use `--help` or `run --help` for all options. Commands work both inside the
`navprobe>` prompt and directly from your terminal (prefix them with `navprobe`).

```bash
navprobe list robots
navprobe list presets
navprobe run --config defaults.toml --preset 05_circle --robot simple_robot
navprobe run --config defaults.toml --loop figure_eight --radius 3 --robot google_robot --no-auto-follow
navprobe run --config defaults.toml --corridor 2 0 --corridor 1.5 90 --width 0.8
navprobe run --config defaults.toml --scenario my-track.json --terrain random --height 0.003 --seed 42
navprobe run --config defaults.toml --robot /path/to/robot.xml --scenario my-track.json
navprobe run --config defaults.toml --scene /path/to/scene.xml
```

Preset selectors accept an exact display name (quoted if it contains spaces) or the
file stem shown by `list presets`. Built-in and saved presets are both available.
Custom robots default to manual controls; registered robots default to automatic
driving (A* for the simple robot on flat dungeons, mazes, and populated
corridors/loops; A* + sensor DWA for TIAGo on flat layouts; line following for
the remaining supported combinations). `--auto-follow` and `--no-auto-follow` override that default for
registered robots. All dimensions, including terrain `--height`, use **metres**;
turns use degrees. Repeat `--corridor LENGTH TURN` for each section, starting with
a zero turn. Use `--spacing`, `--resolution`, `--line-width`, and `--radius` to
configure the same parameters as the editor. JSON/preset settings are loaded first,
then explicit options override them.

Inspect, edit, export, import into the library, and preview scenarios:

```bash
navprobe scenario --config defaults.toml --loop circle --radius 3 --name "My circuit" --output my-track.json
navprobe scenario --config defaults.toml --scenario my-track.json --name "Saved circuit" --save
navprobe scenario --config defaults.toml --scenario my-track.json --width 1
navprobe preview --config defaults.toml --scenario my-track.json
navprobe validate my-track.json
navprobe validate /path/to/scene.xml
navprobe validate /path/to/experiment.zip
```

`scenario` prints JSON when neither `--save` nor `--output` is supplied.
`--description` changes the description; `--library DIRECTORY` selects an alternative
saved-scenario library. Exports refuse to overwrite existing files. `preview` opens
the same top-down schematic as the editor and needs a desktop display.

ZIP modes are detected automatically. Validation does not execute their Python code.
Execution requires explicit trust, just as in the editor:

```bash
navprobe run --config defaults.toml --package robot.zip --preset 05_circle --trust-package
navprobe run --config defaults.toml --package full-experiment.zip --trust-package
navprobe run --config defaults.toml --package full-experiment.zip --menagerie /path/to/mujoco_menagerie --trust-package
```

Only robot ZIPs accept generated-track options. Full experiments and standalone
full ZIP entry-point scripts provide their own environment. `--menagerie` supplies the optional local
dependency; full ZIP entry-point scripts also accept `--run-directory DIRECTORY` to retain
outputs at a chosen location. Imported Python has access to your files and network;
the simulation worker is a separate process, not a security sandbox.

In the interactive prompt, `run ...` starts the worker and returns control immediately.
Use `status`, `stop`, and `restart` to manage it. `restart --config defaults.toml --preset 05_circle` replaces
the run configuration; `restart` alone repeats the last request. A new `run ...`
validates its inputs before stopping the previous worker. `exit`, Ctrl+D, or Ctrl+C
at the prompt stops the worker and exits. Blank input does not repeat commands.
`--gui` opens the editor from the prompt too. Close preview/editor windows to return.

Direct terminal runs wait until the viewer closes; Ctrl+C stops them. Successful
commands return exit code 0, runtime/validation errors return 1, invalid command
syntax returns 2, and interrupted direct runs return 130. Viewer runs need a desktop
with OpenGL; this interface does not add headless simulation or batch execution.

After changing the installed console entry point, reinstall once:

```bash
python -m pip install -e .
```

## Choose an experiment mode

The top selector offers built-in experiments, **Full ZIP testing**, **Robot + controller ZIP on generated track**, and direct scene XML loading. Existing track controls remain available for built-ins and robot packages. Full packages supply their own environment. Full experiment ZIPs containing `python/main.py` and `scenes/` work without `experiment.json` or any particular ZIP/folder name; their script owns the simulation and generated files are retained in a run directory. Imported Python controllers require explicit trust approval and run in the separate simulation worker.

Choosing a built-in robot also chooses its bundled controller. The GUI uses
automatic navigation: the simple robot uses A* on flat mazes, dungeons, and
populated tracks, and line following otherwise; TIAGo base uses sensor DWA,
and TIAGo predictive uses its predictive DWA controller. Both TIAGo options
require flat ground. Google Robot retains line following. **Automatically drive
robot** can disable the bundled controller. **A* grid spacing** and **Navigation
clearance** are enabled only for A*/DWA navigation. Advanced navigation overrides
remain available through CLI `--navigation` and Python `navigation=`.

In the Scenario panel, click **Static obstacles** or **Dynamic obstacles** to
expand their settings. Each heading shows its current object count. Empty groups
start collapsed; loading a scenario with obstacles opens the relevant groups.
Collapsing a group keeps its values and obstacles active; set its count to **0**
to disable placement. **Movement type** selects the dynamic obstacles' motion.

Invalid parameters and generation failures appear in a red-framed status panel
with an **Error:** label and the reason. Correcting the parameters restores the
normal status appearance. The CLI reports the same validation reason on stderr
as `Error: ...` and exits with code 1. Python library calls raise `ValueError`
for invalid settings or unsuccessful sampling; callers can catch it and display
the message. File-access failures raise `OSError` instead.

See [the experiment guide](experiments.md) for the ZIP layout, `experiment.json`, controller API, Menagerie dependencies and extension registries. Runnable source examples are in [examples/](../examples/); run `python examples/make_packages.py` to create both demo ZIPs, then browse to one in its matching mode.

## Import a complete MuJoCo scene

Choose **Import MuJoCo scene XML** in the source selector at the top of the editor, browse to the scene's XML, and click **Open MuJoCo scene**. Use **Restart with imported scene** to replace a running simulation. Switch back to **Generated track** to return to the existing robot, circuit, and terrain editor; its settings are retained.

This mode loads the scene **as supplied** using MuJoCo's XML loader. Relative includes, meshes, and textures must remain in their expected folders. The scene's environment, included robots, physics options, and lighting are preserved; no generated floor, walls, or extra robot are added. XML or missing-asset errors appear in the editor.

An environment-only XML opens without a robot. To drive a robot in it, the complete scene XML must already include that robot and its actuators. Combining a separately selected robot with an imported environment is not part of this mode. Automatic line following is unavailable because an arbitrary scene does not define our controller's ordered route. Where actuators exist, their controls are available in the MuJoCo viewer; there is no new keyboard driving controller. Importing a scene does not execute Python controllers beside the XML.

Imported scenes are selected directly from disk; **Import JSON** and **Save to library** remain specific to generated scenarios. From Python, use `load_scene(path)` and `run(model)` from `navprobe.simulation`.


## Generate a scene without opening the application

The CLI can build the existing ground and wall structures and export an
**environment-only** MuJoCo scene without starting Qt, a viewer, or a simulation:

```bash
python -m navprobe generate --config defaults.toml --corridor 2 0 --corridor 1.5 90 --terrain flat --output scene.xml
python -m navprobe generate --config defaults.toml --loop circle --radius 2 --terrain waves --height 0.02 --output waves.xml
python -m navprobe generate --config defaults.toml --preset 04_zigzag --terrain random --seed 7 --output bumps.xml
python -m navprobe validate scene.xml
python -m navprobe run --config defaults.toml --scene scene.xml
```

`generate` accepts the same preset, scenario JSON, corridor, loop, width, and terrain
options as `run`. Its output defaults to `scene.xml`; existing files are never
overwritten. The output's parent directory must already exist. Random terrain
uses the existing seed; wall layouts still come from explicit corridors or loop
parameters, rather than a new random maze generator.

Flat exports need only the XML. Uneven terrain also produces a sibling directory,
for example `waves_assets/`, containing the road-marking PNG. Keep that directory
beside the XML when moving or sharing it. Height-field elevations are stored in
the XML itself. Existing asset directories are not overwritten either.

The exported scene has no robot or automatic controller. `run --scene` opens it
for inspection using the existing scene-loading workflow. To run a bundled robot
with automatic following, use the same generation options with `run` instead:

```bash
python -m navprobe run --config defaults.toml --preset 04_zigzag --terrain random --seed 7 --robot simple_robot
```

Both CLI generation and the existing GUI/robot workflow use the ordered pipeline
in `simulation/generation.py`: ground and road markings, terrain-aware walls,
optional static objects, optional dynamic cylinders for flat layouts, then lighting. A `GenerationContext` carries the MuJoCo spec, scenario, defaults,
and generated terrain (including elevation queries). `GenerationPipeline` accepts
an ordered tuple of stage callables. Static boxes use a shared stage after
walls; a subsequent stage adds the initial dynamic-cylinder bodies. The managed
runtime supplies bounce motion; XML alone contains only initial poses. Existing presets and scenario JSON remain
compatible; save the scenario JSON alongside an export when you want to retain
editable generation parameters.

Playback speed is a requested wall-clock pacing multiplier, limited by physics
and controller work. It never changes the physics timestep or robot speed.
The live monitor shows requested versus achieved rates. In the editor, restart
the simulation after changing **Simulation playback** to apply the value.
