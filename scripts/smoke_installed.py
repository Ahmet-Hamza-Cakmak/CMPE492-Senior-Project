"""Exercise an installed base wheel outside the checkout, without GUI or Scenic.

Run with a fresh environment's Python after installing the wheel. Uses temporary
outputs, loads MuJoCo models, and steps a managed controller without a viewer.
"""
import importlib.util
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main():
    import navprobe
    from navprobe import Corridor, MazeScenario, Scenario
    from navprobe.robots import EXAMPLES
    from navprobe.scenarios import BUNDLED_DIRECTORY, discover_presets
    from navprobe.scenarios import StaticBox, StaticObjectSettings
    from navprobe.simulation import build_model, load_scene
    from navprobe import export_scene

    source = Path(__file__).resolve().parents[1] / 'src'
    assert not Path(navprobe.__file__).resolve().is_relative_to(source), 'Imported checkout instead of installed wheel'
    for optional in ('PySide6', 'scenic'):
        assert importlib.util.find_spec(optional) is None, f'{optional} unexpectedly installed in base environment'

    def cli(*arguments, code=0):
        with tempfile.TemporaryDirectory(prefix='navprobe-config-') as directory:
            config = Path(directory) / 'defaults.toml'
            config.write_text('version = 1\n')
            if arguments and arguments[0] in ('generate', 'run', 'scenario', 'preview'):
                arguments = (*arguments, '--config', str(config))
            result = subprocess.run([sys.executable, '-m', 'navprobe', *arguments],
                                    capture_output=True, text=True, timeout=90)
        assert result.returncode == code, result.stdout + result.stderr
        return result.stdout + result.stderr

    for command in ((), ('generate',), ('run',), ('scenario',), ('preview',), ('validate',), ('list',)):
        assert 'usage:' in cli(*command, '--help')
    # Both installed console entry points remain available.
    for name in ('navprobe', 'robo-sim-py'):
        executable = Path(sys.executable).with_name(name)
        if not executable.exists():
            executable = Path(shutil.which(name) or '')
        subprocess.run([str(executable), '--help'], check=True, capture_output=True, timeout=30)
    subprocess.run([sys.executable, '-m', 'navprobe.simulation', '--help'],
                   check=True, capture_output=True, text=True, timeout=30)
    assert importlib.util.find_spec('robo_sim_py') is None, 'Old Python namespace unexpectedly distributed'
    assert 'simple_robot' in cli('list', 'robots')
    presets, errors = discover_presets(BUNDLED_DIRECTORY)
    assert presets and not errors, errors
    for example in EXAMPLES:
        model = build_model(example.path, MazeScenario(rows=3, columns=3))
        assert model.ngeom > 0
        if example.key == "tiago_robot":
            assert model.nsensor == 25
    with tempfile.TemporaryDirectory(prefix='navprobe-wheel-smoke-') as directory:
        output = Path(directory) / 'maze.xml'
        cli('generate', '--maze', '--maze-rows', '3', '--maze-columns', '3', '--output', str(output))
        cli('validate', str(output))
        assert load_scene(output).ngeom > 0
        # Concrete placements need no Scenic installation to validate or export.
        saved = Scenario((Corridor(8),), width=2,
                         objects=StaticObjectSettings(count=1),
                         static_objects=(StaticBox(3, .5, .3, .3, .4),))
        assert load_scene(export_scene(saved, Path(directory) / 'saved-box.xml')).ngeom > 0
        from navprobe import load_config, generate_environment, open_simulation
        config_path = Path(directory) / 'experiment.toml'
        config_path.write_text('version = 1\n[scenario]\nmaze = true\nmaze_rows = 3\nmaze_columns = 3\n[run]\nrobot = "simple_robot"\n[output]\nxml = "from-toml.xml"\n')
        config = load_config(config_path)
        assert generate_environment(config).path == Path(directory) / 'from-toml.xml'
        with open_simulation(config_path) as session:
            session.step(3)
            assert session.data.time > 0
    from navprobe import create_scenario, prepare_run, open_simulation, validate_input
    preset = create_scenario(maze=True, maze_rows=3, maze_columns=3, robot="simple_robot")
    request = prepare_run(scenario=preset, robot="simple_robot")
    with open_simulation(request) as session:
        session.step(5)
        assert session.data.time > 0
        session.reset()
        assert session.data.time == 0
    assert session.closed
    with open_simulation(robot="tiago_robot", corridor=((3,0),), width=2) as session:
        session.step(5)
        assert session.controller.follower.last_status == "command_selected"
    from navprobe import DynamicObstacleSettings, DynamicObstacle
    moving = Scenario((Corridor(8),), width=3,
        dynamics=DynamicObstacleSettings(count=1),
        dynamic_objects=(DynamicObstacle(3,0,.25,.5,1.,.35),))
    with open_simulation(robot="tiago_robot", scenario=moving, auto_follow=False) as session:
        before = session.observation
        session.step(100)
        assert len(session.observation.dynamic_obstacles) == 1
        assert session.observation.dynamic_obstacles[0].position != before.dynamic_obstacles[0].position
        session.reset()
        assert session.observation == before
    assert 'mujoco.viewer' not in sys.modules
    assert 'navprobe.cli' not in sys.modules
    for command in (('--gui',), ('preview',)):
        assert 'navprobe[gui]' in cli(*command, code=1)
    print(f'Installed NavProbe {navprobe.__version__}: CLI, presets, all bundled robots, XML export, saved obstacles, and optional-dependency messages passed.')


if __name__ == '__main__':
    main()
