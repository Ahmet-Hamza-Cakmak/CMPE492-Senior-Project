"""Explicit registry: only bundled, trusted controller code is executed."""

from dataclasses import dataclass
from pathlib import Path

from .simple_robot.controller import LineFollower as SimpleFollower
from .google_robot.controller import LineFollower as GoogleFollower
from .tiago_robot.controller import SensorNavigator
from .tiago_predictive_robot.controller import PredictiveNavigator


@dataclass(frozen=True)
class RobotExample:
    key: str
    label: str
    controller: type
    model_path: Path | None = None
    spawn: tuple[float, float, float, float] = (0, 0, 0, 0)

    @property
    def path(self):
        return Path(self.model_path) if self.model_path is not None else Path(__file__).parent / self.key / "robot.xml"


EXAMPLES = [
    RobotExample("simple_robot", "Simple two-wheel robot", SimpleFollower),
    RobotExample("google_robot", "Google Robot (mobile adaptation)", GoogleFollower),
    RobotExample("tiago_predictive_robot", "TIAGo predictive (tracking + DWA)", PredictiveNavigator),
    RobotExample("tiago_robot", "TIAGo base (laser + sonar, A* + DWA)", SensorNavigator),
]


def register_robot(example):
    """Register trusted installed robots before creating the editor window."""
    import math
    if not isinstance(example, RobotExample) or not example.key.isidentifier():
        raise ValueError("Supply a RobotExample with an identifier key.")
    if any(item.key == example.key or item.path.resolve() == example.path.resolve() for item in EXAMPLES):
        raise ValueError("Robot key and model path must be unique.")
    if not example.path.is_file() or not callable(example.controller):
        raise ValueError("Robot needs an existing XML file and controller factory.")
    if len(example.spawn) != 4 or not all(math.isfinite(value) for value in example.spawn):
        raise ValueError("Robot spawn must contain four finite values.")
    EXAMPLES.append(example)


def example_for_path(path):
    resolved = Path(path).expanduser().resolve()
    return next((example for example in EXAMPLES if example.path.resolve() == resolved), None)


def controller_mode(robot_path, scenario, mode="auto"):
    from ..scenarios import DungeonScenario, MazeScenario
    example = example_for_path(robot_path)
    if mode not in ("auto", "line", "astar", "dwa"):
        raise ValueError("Controller mode must be auto, line, astar or dwa.")
    if example is not None and example.key in ('tiago_robot', 'tiago_predictive_robot'):
        if scenario.terrain.mode != 'flat' or mode not in ('auto', 'dwa'):
            raise ValueError('TIAGo automatic navigation requires flat ground and auto/dwa mode; disable automatic driving for manual simulation.')
        return 'dwa'
    if mode == 'dwa':
        raise ValueError('DWA requires the sensor-equipped tiago_robot or tiago_predictive_robot on flat ground.')
    supported = (example is not None and example.key == "simple_robot" and scenario.terrain.mode == 'flat')
    if mode == "auto":
        needs_planning = isinstance(scenario, (DungeonScenario, MazeScenario)) or scenario.objects.count > 0
        return "astar" if supported and needs_planning else "line"
    if mode == "astar" and not supported:
        raise ValueError("A* requires the simple_robot on a generated flat scenario; use auto or line for other scenarios.")
    return mode


def create_controller(robot_path, model, scenario, *, mode="auto", resolution=.25, clearance=None):
    example = example_for_path(robot_path)
    if example is None:
        raise ValueError("Automatic driving requires a registered example robot.")
    if controller_mode(robot_path, scenario, mode) == "astar":
        from .simple_robot.controller import NavigationFollower
        return NavigationFollower(model, scenario, resolution=resolution, clearance=clearance)
    if example.key in ("tiago_robot", "tiago_predictive_robot"):
        return example.controller(model, scenario, resolution=resolution, clearance=clearance)
    return example.controller(model, scenario)
