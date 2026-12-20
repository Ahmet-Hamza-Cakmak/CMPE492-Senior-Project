# Tests and report use cases

[Documentation index](README.md) · [Development and coverage](development.md)

The automated suite verifies the implemented subset of report Chapter 5. The
report also contains target requirements; a passing suite does not establish
that every target is implemented. Test docstrings identify the relevant use
cases and requirement numbers. Requirements referenced by a test may be only
partially verified, as described below.

## Levels and evidence

| Level | New test file | Evidence |
| --- | --- | --- |
| Unit | [test_report_units.py](../tests/test_report_units.py) | Population boundaries and invalid numeric input; concrete motion assignments; measurement interpretation, units, serialization, yaw/acceleration, and independent outcomes using synthetic observations. |
| Integration | [test_report_integration.py](../tests/test_report_integration.py) | Real configuration, Scenic, MuJoCo, controllers, and monitoring together; physical contact followed by arrival, cleanup after controller errors, imported-scene limitations, and explicit exports. Some test controllers inject known poses to establish predictable measurements. |
| End-to-end | [test_report_e2e.py](../tests/test_report_e2e.py) | Actual CLI subprocesses and fresh Python consumers with real physics/controllers. Covers every layout family, all three maze algorithms, supplied full-scene/robot ZIPs, built-in inputs, mixed population, and invalid-input failure. No native viewer or physics implementation is mocked. |
| GUI interaction | [test_gui_workflows.py](../tests/test_gui_workflows.py) | QTest mouse/keyboard interaction with the real editor, validation, configuration, and execution/results controls. The production worker command is substituted with a headless test worker using fixed robot/control settings. Existing worker-argument tests cover dispatch; these checks do not automate the separate MuJoCo window. |

Existing geometry, navigation, monitoring, package, and interface tests remain
part of the same suite. The filename `test_report_*` identifies use-case
traceability rather than a separate test framework; all files use `unittest`.

## Use-case and requirement mapping

| Report scenario | Verification | Main requirement references | Limits |
| --- | --- | --- | --- |
| UC-01: configure and generate | Unit boundaries; CLI TOML → XML/JSON → validation for corridors, loops, circular-room dungeons, DFS/Prim/Growing Tree mazes; GUI editing and invalid input | 1.1.1.1, 1.1.1.3–4, 1.1.1.6, 1.2.1.2–5 | Checks supported settings and current geometric validation, not arbitrary mission policies. |
| UC-01: static and dynamic population | TOML → Scenic placements → MuJoCo model → current-state observations, with mixed bounce/go-stop assignments | 1.2.1.1, 1.2.1.4–5, 1.2.3.2, 1.2.3.6 | Dynamic blockage is allowed. Geometric connectivity is not a controller-success guarantee. |
| UC-01: explicit storage/export | Frozen placements survive JSON reload and XML compilation; generation and execution do not implicitly create scenario archives | 1.2.2.1–2 | Explicit persistence is tested; no historical replay service is implied. |
| UC-02: three input modes | Fresh-process physical runs using a bundled robot, supplied robot/controller ZIP with generated geometry, and supplied full-scene/controller ZIP | 1.1.2.1, 1.1.4.2, 1.2.2.3, 1.2.3.1 | Managed full ZIPs are tested here; existing experiment tests cover standalone scripts. |
| UC-02: known outcomes | Contact then arrival, repeated/sustained contact, actual dynamic strikes, controller errors and cleanup, reset | 1.2.3.3–5, 1.2.4.2, 1.2.4.7 | Test harnesses bound their own work to detect hangs; the application has no simulation-time limit. |
| UC-03: inspect results | Unavailable vs false, immutable earlier measurements, first-arrival retention, simultaneous collision/arrival outcomes, live GUI messages and failure reporting | 1.1.3.1, 1.2.3.5, 2.2.4.1 | Current per-run measurements are tested; controller comparison and aggregate exports are not implemented. |
| Shared interfaces | Existing CLI/library parity tests plus GUI interactions, real command parsing, and TOML workflows | 1.1.4.1–2, 1.2.4.4–5, 1.2.4.7 | Passing targeted workflows does not verify every possible combination. |

## Running the suite

Install `.[all,dev]` in a development environment. From the repository root:

```bash
QT_QPA_PLATFORM=offscreen MPLBACKEND=Agg \
python -m coverage run -m unittest discover -s tests -v
python -m coverage report -m
python -m coverage html
```

To run a level separately, use discovery patterns such as:

```bash
python -m unittest discover -s tests -p 'test_report_units.py' -v
python -m unittest discover -s tests -p 'test_report_integration.py' -v
python -m unittest discover -s tests -p 'test_report_e2e.py' -v
QT_QPA_PLATFORM=offscreen python -m unittest discover -s tests -p 'test_gui_workflows.py' -v
```

The existing CI workflow discovers these files automatically. Tests create their
own temporary inputs/outputs and clean them up. Coverage reports and local VS
Code settings stay Git-ignored. CLI/Python subprocesses are exercised by the
tests, but the default parent-process coverage run does not measure their code.

## Watching the GUI tests

The default is fast offscreen execution. To watch on a Wayland desktop, activate
this checkout's virtual environment and run:

```bash
QT_QPA_PLATFORM=wayland NAVPROBE_GUI_TEST_DELAY_MS=700 \
python -m unittest discover -s tests -p 'test_gui_workflows.py' -v
```

For X11 use `QT_QPA_PLATFORM=xcb`. The optional delay is in milliseconds, from
0 to 5000, with default 0. Each visible action pauses while Qt keeps processing
events; test windows show the current test name. Set 1500 for slower viewing.
Only this GUI workflow suite uses the delay. Native MuJoCo viewer interaction
is still replaced by the test worker; error/file-chooser dialog presentation
is mocked where documented. CI remains fast when the variable is unset.

## Recorded verification

The most recent full local run passed **196 test methods** with no failures,
errors, or skips in **185.119 seconds**. Statement (line) coverage was
**4418/4999 (88.38%)** and branch coverage was **1325/1676 (79.06%)**.
Coverage.py's combined statement-and-branch score was 86.04%; it is not the
line-only percentage. The scope and subprocess exclusions described above apply.
This is a recorded local result, not a live CI status or a guarantee for later changes.

Environment: Linux x86-64, Python 3.14.4, MuJoCo 3.15.0, PySide6 6.11.2,
Scenic 3.1.1, NumPy 2.5.3, Shapely 2.2.0, and coverage.py 7.18.0.
Unexecuted paths include substantial parts of the optional predictive TIAGo
controller; aggregate coverage does not imply equal coverage of every workflow.

Supplementary native Wayland checks used the editor and unmodified production
MuJoCo workers: TOML import, live robot/obstacle measurements, playback edits,
restart with a replacement worker, stop, retained results, and editor closure
passed. Captured editor images showed readable monitoring text. These were
scripted Qt events, not physical mouse or operating-system title-bar checks.

The actual passive viewer completed physics updates, measurement reset, and
monitoring updates, but its process then exited with a segmentation fault
during shutdown. Three minimal MuJoCo-only controls reproduced the failure
without importing NavProbe. This demonstrates an independent reproduction in
the installed native desktop stack, not an established root cause. Clean
native-viewer shutdown remains unresolved. Passing headless tests and editor
start/restart/stop checks do not remove this limitation.

## Remaining acceptance work

- Manually check the native MuJoCo viewer on a real desktop: readability,
  interaction, closing, and behavior on the supported graphics systems.
- Run and document a selected seed/size/population matrix, including generation
  rejection and performance observations. The focused automated cases are not an
  exhaustive randomized robustness study.
- Record clean-install and platform validation alongside test counts and
  coverage. Existing CI package checks supply part of this evidence.
- Test-harness wait limits only detect stalled tests; the application has no
  built-in simulation-time limit.
- Configurable contact policies/target regions, campaigns and aggregate results,
  the general map contract, and the future sensor interface are not established
  by this test mapping and remain outside the verified implementation scope.

A robot colliding or not arriving can be a valid experimental outcome. A
framework crash, incorrect measurement, or accepted invalid input is a different
kind of failure and should be reported separately in Chapter 7.
