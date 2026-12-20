# NavProbe documentation

[Project overview and quick start](../README.md)

## Using NavProbe

1. [Install NavProbe](installation.md): choose the base package or optional extras.
2. [Configure with TOML](configuration.md): the default CLI/library workflow and optional GUI import.
3. [Use the Python library](api.md): shared options/services, headless sessions, viewers, and worker control.
4. [Use the CLI and run simulations](usage.md): commands, imported scenes, and export workflows.
5. [Configure scenarios](scenarios.md): corridors, loops, dungeons, mazes, terrain, obstacles, and navigation.
6. [Import experiment packages](experiments.md): robot/controller packages and complete experiments.
7. [Dynamic obstacles](dynamic-obstacles.md): Scenic placement, bounce/go-stop/mixed motion, and current-state observations.
8. [Runtime monitoring](monitoring.md): collision events, goal arrival, simulation time, and telemetry.
9. [Predictive TIAGo](tiago-predictive.md): additional controller, tracking assumptions, and limitations.

## Developing NavProbe

- [Architecture and extensions](development.md).
- [Build and validate distributions](packaging.md).
- [CI and releases](ci.md): automated checks, required merge checks, and release-only PyPI publishing.
- [Testing](testing.md): test levels, use-case mapping, recorded coverage, and known limitations.
- [Project licence](../LICENSE) and [third-party notices](../THIRD_PARTY_NOTICES.md).

Documentation lives alongside the source so changes can be reviewed and released
together. The [GitHub wiki](https://github.com/Ahmet-Hamza-Cakmak/CMPE492-Senior-Project/wiki)
provides project requirements and design diagrams; these versioned guides describe
package installation and usage.
