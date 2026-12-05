"""Strict, versioned TOML input shared by the library and user interfaces."""
from dataclasses import dataclass, fields
import math
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib

from .services import ScenarioOptions
from .execution import RunOptions

_STRINGS = {'scenario', 'preset', 'scenic', 'loop', 'maze_algorithm', 'room_shape',
            'object_placement', 'robot_body', 'robot', 'terrain', 'library', 'name',
            'description', 'scene', 'package', 'dynamic_controller', 'navigation', 'menagerie', 'run_directory'}
_BOOLS = {'maze', 'dungeon', 'auto_follow'}
_INTS = {'scenic_seed', 'maze_rows', 'maze_columns', 'rooms', 'layout_seed',
         'static_objects', 'object_seed', 'dynamic_objects', 'dynamic_seed', 'motion_seed', 'resolution', 'seed'}
_PATHS = {'scenario', 'scenic', 'library', 'scene', 'package', 'menagerie', 'run_directory'}
_SCENARIO = {f.name for f in fields(ScenarioOptions)}
_RUN = {f.name for f in fields(RunOptions)} - _SCENARIO - {'trust_package', 'approved_sha256'}
# These shared settings may be specified in either table, but never both.
_SHARED = {'robot', 'robot_radius', 'footprint_margin', 'robot_body'}
_OUTPUT = {'xml', 'json', 'save'}


def _path(value, base):
    path = Path(value).expanduser()
    return (base / path).resolve() if not path.is_absolute() else path.resolve()


def _values(table, allowed, label, base):
    if not isinstance(table, dict):
        raise ValueError(f'{label} must be a TOML table.')
    unknown = set(table) - allowed
    if unknown:
        raise ValueError(f'Unknown {label} setting(s): {", ".join(sorted(unknown))}. Use underscore names; see docs/configuration.md.')
    result = {}
    for key, value in table.items():
        location = f'{label}.{key}'
        if key == 'corridor':
            if not isinstance(value, list) or not value or any(
                not isinstance(pair, list) or len(pair) != 2 or any(
                    isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                    for v in pair) for pair in value):
                raise ValueError(f'{location} must be an array of [length_metres, turn_degrees] pairs.')
            value = tuple(tuple(pair) for pair in value)
        elif key in _STRINGS or key in ('xml', 'json'):
            if not isinstance(value, str) or (not value.strip() and key != 'description'):
                raise ValueError(f'{location} must be a nonempty string.')
        elif key in _BOOLS or key == 'save':
            if type(value) is not bool:
                raise ValueError(f'{location} must be a boolean.')
        elif key in _INTS:
            if type(value) is not int:
                raise ValueError(f'{location} must be an integer.')
        elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{location} must be a finite number.')
        if key in _PATHS or key in ('xml', 'json'):
            value = _path(value, base)
        elif key == 'robot':
            from .assets import EXAMPLES
            if value not in {entry.key for entry in EXAMPLES}:
                value = _path(value, base)
        result[key] = value
    return result


@dataclass(frozen=True)
class ExperimentConfig:
    """Parsed input; construction does not sample a scene or execute controllers."""
    path: Path
    scenario_options: ScenarioOptions
    run_options: RunOptions
    xml_output: Path | None = None
    json_output: Path | None = None
    save: bool = False


def load_config(path):
    """Read TOML version 1, reject unknown/type-invalid keys, resolve relative paths.

    Domain ranges and layout/controller compatibility are checked by the normal
    preparation services. Loading alone does not run Scenic or import controllers.
    """
    path = Path(path).expanduser().resolve()
    if path.suffix.lower() != '.toml':
        raise ValueError('Configuration must be a .toml file.')
    try:
        with path.open('rb') as stream:
            document = tomllib.load(stream)
    except (OSError, ValueError) as exc:
        raise ValueError(f'Cannot read TOML configuration {path}: {exc}') from exc
    unknown = set(document) - {'version', 'scenario', 'run', 'output'}
    if unknown:
        raise ValueError(f'Unknown configuration table(s): {", ".join(sorted(unknown))}.')
    if type(document.get('version')) is not int or document['version'] != 1:
        raise ValueError('TOML configuration requires version = 1.')
    scenario = _values(document.get('scenario', {}), _SCENARIO, 'scenario', path.parent)
    run = _values(document.get('run', {}), _RUN | _SHARED, 'run', path.parent)
    duplicate = set(scenario) & set(run)
    if duplicate:
        raise ValueError(f'Settings must appear only once, in scenario or run: {", ".join(sorted(duplicate))}.')
    output = _values(document.get('output', {}), _OUTPUT, 'output', path.parent)
    combined = {**scenario, **run}
    # Robot sizing is shared by generation and execution.
    generation = {key: value for key, value in combined.items() if key in _SCENARIO}
    from .services import _validate_source
    _validate_source(ScenarioOptions(**generation))
    if sum(key in combined for key in ('robot', 'scene', 'package')) > 1:
        raise ValueError('Choose only one execution source: robot, scene, or package.')
    return ExperimentConfig(path, ScenarioOptions(**generation), RunOptions(**combined),
                            output.get('xml'), output.get('json'), output.get('save', False))
