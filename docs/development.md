# Architecture and Python API

[Documentation index](README.md) · [Project README](../README.md)

Commands and source paths assume the repository root unless stated otherwise.

## Project organization

The API and implementation both live under [src/navprobe/](../src/navprobe/).
See the [Python API guide](api.md) for supported imports and examples. Code is
grouped by responsibility:

| Area | What belongs here |
| --- | --- |
| [services.py](../src/navprobe/services.py) | Scenario options, configuration, catalogs, explicit JSON/XML export, and input validation. |
| [execution.py](../src/navprobe/execution.py) | Run options/requests, launch validation, managed headless sessions, viewer execution, and worker control. |
| [interfaces.py](../src/navprobe/interfaces.py) | Explicit optional GUI/preview entry points, loaded only when requested. |
| [footprint.py](../src/navprobe/footprint.py) | Initial collision-footprint inference and shared connectivity preparation. |
| [ui/](../src/navprobe/ui/) | [editor.py](../src/navprobe/ui/editor.py) contains the PySide6 window and process controls; [preview.py](../src/navprobe/ui/preview.py) draws the track preview. |
| [scenarios/](../src/navprobe/scenarios/) | [__init__.py](../src/navprobe/scenarios/__init__.py) defines corridor and loop geometry; [library.py](../src/navprobe/scenarios/library.py) loads/saves scenarios; [presets/](../src/navprobe/scenarios/presets/) holds built-in track and maze configurations. |
| [simulation/](../src/navprobe/simulation/) | [__init__.py](../src/navprobe/simulation/__init__.py) builds and runs MuJoCo models; [walls.py](../src/navprobe/simulation/walls.py) calculates wall geometry; [__main__.py](../src/navprobe/simulation/__main__.py) is the separate viewer process entry point. |
| [assets/](../src/navprobe/assets/) | [__init__.py](../src/navprobe/assets/__init__.py) registers robot examples; [tracking.py](../src/navprobe/assets/tracking.py) provides shared driving logic. Each robot folder keeps its controller, XML, and supporting assets together. |
| [experiments/](../src/navprobe/experiments/) | Validates ZIP packages and manifests; defines the controller context, lifecycle and robot placement. |
| [tests/](../tests/) | Geometry, driving, UI, persistence, and worker-process regression tests. |

The package's [__main__.py](../src/navprobe/__main__.py) is intentionally small: it starts the terminal interface; `--gui` opens the editor. Small robot controller files are also intentional—they configure shared tracking logic rather than duplicate it. Package marker files establish Python import boundaries.

To change the UI, start in the UI folder. To add a preset, add JSON in the preset folder. To add a robot, create its asset folder and register it in the asset registry. To change physics or walls, use the simulation folder.

Use `navprobe` imports for integrations. CLI and GUI translate interface values into `ScenarioOptions` and `RunOptions`,
then call shared application services. Domain validation and execution dispatch
are owned by the library. Short convenience modules such as `navprobe.generation` expose
related operations without duplicating their logic. Earlier Python integrations
need the import changes described in the [migration guide](api.md#migrating-earlier-alpha-integrations);
saved scenario formats are unchanged.

## Robot files

Select a complete MJCF model with a `<mujoco>` root. Keep any included XML, meshes, and textures at the paths referenced by that model; the loader reads from its original directory using MuJoCo's [model editing API](https://mujoco.readthedocs.io/en/stable/python.html#model-editing). There is no need to select each asset separately. Missing assets or invalid models are reported in the form. Source model files are never modified.

Use a robot-only model without its own floor or scenery. The generated floor surface is at z=0. Position the robot at `(0, 0)` with the correct body height for its wheels and orient its forward direction along +X. Model poses, actuators and sensors are retained. A mobile robot needs a free joint or suitable planar joints; a fixed robot stays fixed.

The small example robot includes two driven wheels, front and rear low-friction supports, motor actuators, and a sensor mounting site. Both examples use automatic controllers with **ideal geometric sensing**: the known, ordered track center line and MuJoCo's robot pose. They steer toward a look-ahead point on the route (12 cm for the small robot, 16 cm for Google Robot) and control wheel speeds through bounded motor torques. Motion comes from wheel contact and physics, without teleporting the robot or setting its pose.

This is a baseline path-following controller, **not a camera or reflectance sensor simulation**. It has no perception noise and knows the route through intersections. It slows for heading errors, stops within roughly 5 cm of the endpoint, and brakes if it strays more than 30 cm from the current section. Resetting the simulation resets controller progress. Each example configures its own wheel dimensions, speed, steering limits, and motor feedback gain; custom robots still require their own control integration.

Straight routes, left/right 90° turns, a 135° turn, and a three-section route are covered by physics tests. Extremely short sections, narrow corridors, and other sharp/self-overlapping layouts are not guaranteed to be traversable by this robot.

After updating the source, reinstall before launching (or use `python -m pip install -e .` during development):

```bash
python -m pip install .
python -m navprobe
```

## Example layout and adding robots

Each example keeps its model and controller together:

- [assets/simple_robot/](../src/navprobe/assets/simple_robot/): [robot.xml](../src/navprobe/assets/simple_robot/robot.xml) and [controller.py](../src/navprobe/assets/simple_robot/controller.py).
- [assets/tiago_robot/](../src/navprobe/assets/tiago_robot/): self-contained TIAGo model, laser/sonar/IMU sensors, and A* + DWA navigation; automatic control supports flat layouts.
- [assets/tiago_predictive_robot/](../src/navprobe/assets/tiago_predictive_robot/): additional predictive controller and obstacle tracker using the shared TIAGo assets; see [prediction assumptions](tiago-predictive.md).
- [assets/google_robot/](../src/navprobe/assets/google_robot/): [robot.xml](../src/navprobe/assets/google_robot/robot.xml), [controller.py](../src/navprobe/assets/google_robot/controller.py), meshes/textures, upstream license, and [adaptation notes](../src/navprobe/assets/google_robot/MODEL_NOTES.md).

The Google example adapts the Menagerie fixed-base robot with a free base, driven wheels, approximate base inertia and support contacts. Its controller holds the arm while driving. The original Menagerie checkout is not needed at runtime. The added base dynamics are approximations, not a hardware-calibrated model. Start with the default 0.8 m corridor width or wider.

[assets/tracking.py](../src/navprobe/assets/tracking.py) contains the shared steering and wheel-feedback algorithm. Robot-specific controllers configure or extend it. [assets/__init__.py](../src/navprobe/assets/__init__.py) maps each bundled model to its controller and supplies the GUI choices. The obsolete top-level controller wrapper has been removed; import a robot-specific controller directly if needed.

To add another supported example, create a package under the assets directory with its model, assets, controller and `__init__.py`, then register a `RobotExample` in the registry. Controllers accept `(model, scenario)` and provide `update(data)`. Registering it makes it appear in the GUI without adding robot-specific GUI or simulation branches. Custom XML can still be loaded for manual simulation; Python files beside arbitrary XML are never automatically executed. Additional asset file formats must also be included in the package-data configuration.

## Shared TOML configuration

`configuration.py` reads versioned TOML with strict key/type checks and path
resolution relative to the file. It returns shared option dataclasses without
sampling or running controllers. Services accept paths/loaded configurations;
CLI overrides and optional GUI import adapt this same loader. Python 3.10 uses
`tomli`; Python 3.11+ uses the standard-library `tomllib`. See
[configuration documentation](configuration.md).

## Python API and verification

```python
from navprobe import RunOptions, open_simulation

with open_simulation(RunOptions(maze=True, maze_rows=3, maze_columns=3)) as session:
    session.step(1000)
    print(session.data.time)
```

Run headless tests after installation with `python -m unittest discover -s tests`. These check geometry, validation, model loading, actual driving through turns, endpoint braking, and controller reset; the Qt editor tests use offscreen rendering, while interactive MuJoCo requires a desktop display.

The [project wiki](https://github.com/Ahmet-Hamza-Cakmak/CMPE492-Senior-Project/wiki)
contains project requirements and design diagrams.

## Dynamic population and execution

`scenarios/dynamic.py` owns settings, concrete records, Scenic sampling, and
initial validation. `simulation/dynamic.py` owns the `MOTION_CONTROLLERS` registry,
continuous motion checks, and seeded bounce policies. Add future controller
implementations there and extend the settings validation/interface choices.
`world.py` contains current-state snapshots without policy objects. Managed
headless/viewer loops share this runtime; controllers receive a map context with
dynamic policy settings stripped and an attached current `WorldView`.

## Test coverage and VS Code

Coverage is an optional development tool, not a runtime dependency. Install the
full test integrations and developer tools in your selected virtual environment:

```bash
python -m pip install -e ".[all,dev]"
```

In VS Code, install Microsoft's Python extension, use **Python: Select
Interpreter** to select that environment, and configure **unittest**, folder
`tests`, pattern `test_*.py`. Open the Testing panel and choose **Run Tests with
Coverage**, or run **Test: Run All Tests with Coverage** from the Command Palette.
The Test Coverage view shows percentages and editor highlights. Coverage 7.7+
is required for VS Code's branch coverage display.

The current checkout has ignored `.vscode/settings.json` configured for unittest
and its `.venv~` interpreter. Select the interpreter explicitly if VS Code already
remembers another one; a default path does not replace an existing selection.
Local editor settings and generated coverage data/reports are not committed.

For a repeatable terminal run from the repository root:

```bash
QT_QPA_PLATFORM=offscreen MPLBACKEND=Agg \
python -m coverage run -m unittest discover -s tests -v
python -m coverage report -m
python -m coverage html
```

Open `htmlcov/index.html` for a browser report. `pyproject.toml` enables branch
coverage and scopes reports to NavProbe code; tests, examples, and development
environments are excluded. Tests run in the current process are measured;
subprocess workers and independently launched scripts are not automatically
included. Python coverage also does not measure Scenic source or native MuJoCo
code. State these limits alongside any coverage percentages in the report.

The installed wheel excludes tests; the source distribution includes them for
verification. Coverage itself is only installed when the `dev` extra is selected.

See [testing levels and report traceability](testing.md) for the unit, integration,
end-to-end, and GUI interaction suites and their acceptance-test limitations.
