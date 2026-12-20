# Installation

[Documentation index](README.md) · [Project README](../README.md)

Commands and source paths assume the repository root unless stated otherwise.

## Install and run

Python **3.10 or newer** is required. Scene generation and validation do not need
a desktop; the editor, schematic preview, and MuJoCo viewer need graphics support.
Local validation uses Python 3.14 on Linux. Configured CI covers Python 3.10 and
3.14 on Ubuntu; this is not evidence that a particular remote run passed.
Windows and macOS have not received equivalent project-level validation.

These guides describe GitHub `main`. A PyPI release contains the code from its
release tag and can lag behind the current checkout. Use source installation
below when following the latest TOML, dynamic-obstacle, and monitoring examples.

Install the alpha release from PyPI:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --pre navprobe  # CLI, geometry, and MuJoCo
navprobe --help
```

Choose optional dependencies as needed:

```bash
python -m pip install --pre "navprobe[gui]"     # editor and schematic preview
python -m pip install --pre "navprobe[scenic]"  # constrained obstacle sampling
python -m pip install --pre "navprobe[all]"     # both GUI and Scenic
navprobe --gui
```

APIs and behaviour may change during alpha development. To upgrade to the latest
available PyPI prerelease, use `python -m pip install --upgrade --pre "navprobe[all]"`.

On Windows activate with `.venv\Scripts\activate`.

## Install from source

From a local checkout, use `python -m pip install ".[all]"`. For development,
use `python -m pip install -e ".[all,dev]"` instead. You can also install directly
from GitHub (requires Git):

```bash
python -m pip install "navprobe[all] @ git+https://github.com/Ahmet-Hamza-Cakmak/CMPE492-Senior-Project.git"
```

To install a downloaded wheel, use
`python -m pip install /path/to/navprobe-0.1.0a3-py3-none-any.whl`.

## First configuration

Save this as `experiment.toml`:

```toml
version = 1
[scenario]
maze = true
maze_rows = 3
maze_columns = 3
cell_size = 3.0
width = 2.0
layout_seed = 7
[run]
robot = "simple_robot"
navigation = "astar"
```

```bash
navprobe validate experiment.toml
navprobe generate --config experiment.toml --output maze.xml
navprobe run --config experiment.toml
```

Generation requires no viewer. The last command opens a viewer and needs a
desktop display. Existing exports are not overwritten. See [configuration](configuration.md)
for the full schema and a headless [Python example](api.md#default-toml-configuration).

## Commands and platform notes

`python -m navprobe` is equivalent to `navprobe`. The older `robo-sim-py` console
command remains an alias. The implementation and Python API use `navprobe`;
see [migration guidance](api.md#migrating-earlier-alpha-integrations) for earlier imports.
The scenario API is also available as `from navprobe import MazeScenario`.
Installing the GUI extra is necessary for `--gui` and `preview`; opening a
MuJoCo simulation viewer itself does not require PySide6.

On macOS the application launches the MuJoCo worker using `mjpython`. On Linux,
Qt may require system graphics libraries; an `xcb-cursor` error on Ubuntu/Debian
can require `libxcb-cursor0`. An optional Python extra does not install operating
system graphics drivers or display servers.

Native passive-viewer shutdown has produced a segmentation fault in the local
Linux desktop environment, including minimal MuJoCo-only control examples.
The exact cause is unresolved; see [verification results](testing.md#recorded-verification).
This is separate from robot navigation outcomes and from headless test success.
