# NavProbe

**Randomized navigation scenarios and simulation testing for mobile robots.**

Generate environments, place static obstacles with Scenic, and test robot
controllers in MuJoCo through a Python library. The command line and optional
graphical editor use the same configuration and execution services.

- Corridors, loops, BSP dungeons, and DFS/Prim/Growing Tree mazes.
- Configurable terrain, dimensions, seeds, static boxes, and bouncing or go-stop dynamic cylinders.
- Saved scenarios and environment-only XML export.
- Bundled simple, Google, and reactive/predictive TIAGo examples, plus imported robot/controller packages.
- Obstacle-aware A* for the simple robot and A* + sensor DWA for TIAGo on flat layouts.

Managed runs report collisions, goal arrival, simulation time, and live telemetry.
See [runtime monitoring](docs/monitoring.md) and [dynamic obstacles](docs/dynamic-obstacles.md).

## Installation

Requires **Python 3.10+**. Generation and validation work without a desktop;
the graphical editor, preview, and simulation viewer require graphics support.

Install the current alpha release from [PyPI](https://pypi.org/project/navprobe/)
in a virtual environment:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --pre "navprobe[all]"
```

On Windows, activate with `.venv\Scripts\activate` instead.
Choose the installation that fits your workflow:

| Command | Includes |
| --- | --- |
| `pip install --pre navprobe` | Python library, CLI, geometry, and MuJoCo |
| `pip install --pre "navprobe[gui]"` | Base package plus graphical editor and preview |
| `pip install --pre "navprobe[scenic]"` | Base package plus constrained scenario sampling |
| `pip install --pre "navprobe[all]"` | Both GUI and Scenic |

**NavProbe is in alpha: APIs and behaviour may change.** The `--pre`
flag enables installation of prereleases. These guides describe GitHub `main`;
a PyPI release contains the code from its release tag. For the latest features:

```bash
python -m pip install "navprobe[all] @ git+https://github.com/Ahmet-Hamza-Cakmak/CMPE492-Senior-Project.git"
```

See the
[installation guide](docs/installation.md) for source installation, upgrades,
platform notes, and compatibility.

## Python library

Use a [TOML configuration](docs/configuration.md) for generation and simulation:

```python
from navprobe import generate_environment, open_simulation

generate_environment("experiment.toml")
with open_simulation("experiment.toml") as simulation:
    simulation.step(1000)
```

Existing Python option/keyword calls remain supported alongside TOML.
See the [Python API guide](docs/api.md).

## Quick start

Open the editor:

```bash
navprobe --gui
```

Copy [examples/experiment.toml](examples/experiment.toml), then generate or run:

```bash
navprobe generate --config experiment.toml
navprobe run --config experiment.toml
# Sensor-equipped TIAGo example:
navprobe run --config examples/tiago.toml
# Bouncing agents with bounded angle/speed variation:
navprobe run --config examples/dynamic-bounce.toml
```

CLI generation/run workflows require a TOML file. The GUI's **Load TOML** action
is optional; configuring scenarios through widgets still works.

Use `navprobe --help`, `navprobe generate --help`, or `navprobe run --help` for
options. Running `navprobe` alone opens the interactive prompt.
`python -m navprobe` is equivalent. Python imports and implementation modules
use `navprobe`; `robo-sim-py` remains an alias for the terminal command.

## Documentation

| Guide | Contents |
| --- | --- |
| [Installation](docs/installation.md) | Dependencies, optional extras, platform requirements |
| [TOML configuration](docs/configuration.md) | File schema, examples, relative paths, and overrides |
| [CLI and simulation](docs/usage.md) | Commands, interactive prompt, importing scenes, exporting XML |
| [Scenarios and navigation](docs/scenarios.md) | Layouts, terrain, Scenic obstacles, seeds, A*, playback speed |
| [Experiment packages](docs/experiments.md) | Import formats and controller interfaces |
| [Runtime monitoring](docs/monitoring.md) | Collision events, goal arrival, time, and telemetry |
| [Testing](docs/testing.md) | Test levels, verification results, and known limitations |
| [Development](docs/development.md) | Architecture, Python API, robot extensions, testing |
| [Packaging](docs/packaging.md) | Building and checking wheel/source distributions |

These guides are versioned with the code. Start at the
[documentation index](docs/README.md).

## Licence

Original project code is **MIT-licensed**. Bundled Google Robot and TIAGo model assets
retain **Apache-2.0**. See [LICENSE](LICENSE) and
[third-party notices](THIRD_PARTY_NOTICES.md).
