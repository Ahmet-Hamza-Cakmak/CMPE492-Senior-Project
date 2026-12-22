"""TOML schema, shared services, CLI precedence, and optional GUI loading."""
from contextlib import redirect_stdout, redirect_stderr
from dataclasses import replace
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from navprobe import (load_config, create_scenario, generate_environment,
                      prepare_run, open_simulation, validate_input)
from navprobe import cli


MAZE = '''version = 1
[scenario]
maze = true
maze_rows = 3
maze_columns = 4
maze_algorithm = "prim"
width = 2.0
layout_seed = 7
[run]
robot = "simple_robot"
navigation = "astar"
simulation_speed = 3.0
[output]
xml = "scene.xml"
json = "scenario.json"
'''


class ConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.path = self.root / 'experiment.toml'
        self.path.write_text(MAZE)

    def tearDown(self):
        self.directory.cleanup()

    def invoke(self, *arguments):
        output = io.StringIO()
        with redirect_stdout(output), redirect_stderr(output):
            code = cli.main(list(arguments))
        return code, output.getvalue()

    def test_configuration_is_silent_and_does_not_sample_or_execute(self):
        with patch('navprobe.services.configure_scenario', side_effect=AssertionError('Sampled')):
            config = load_config(self.path)
        self.assertEqual(config.run_options.robot, 'simple_robot')
        self.assertEqual(config.scenario_options.robot, 'simple_robot')
        self.assertEqual(config.xml_output, self.root/'scene.xml')
        self.assertEqual(list(self.root.iterdir()), [self.path])
        self.assertEqual(validate_input(self.path).kind, 'config')

    def test_library_accepts_path_or_loaded_config_and_steps_without_viewer(self):
        config = load_config(self.path)
        self.assertEqual(create_scenario(self.path), create_scenario(config))
        request = prepare_run(self.path)
        self.assertEqual(request.scenario, create_scenario(self.path).scenario)
        self.assertEqual(request.options.simulation_speed, 3.)
        generated = generate_environment(config)
        self.assertEqual(generated.path, self.root/'scene.xml')
        self.assertTrue(generated.path.is_file())
        self.assertFalse((self.root/'scenario.json').exists())  # Exports stay explicit.
        with open_simulation(config) as simulation:
            simulation.step(3)
            self.assertGreater(simulation.data.time, 0)

    def test_relative_paths_are_based_on_config_not_working_directory(self):
        self.path.write_text('''version = 1
[scenario]
scenario = "saved.json"
library = "presets"
[run]
robot = "robots/custom.xml"
[output]
json = "out.json"
''')
        config = load_config(self.path)
        self.assertEqual(config.scenario_options.scenario, self.root/'saved.json')
        self.assertEqual(config.run_options.robot, self.root/'robots/custom.xml')
        self.assertEqual(config.scenario_options.library, self.root/'presets')
        self.assertEqual(config.json_output, self.root/'out.json')

    def test_strict_schema_types_and_invalid_files(self):
        invalid = (
            ('', 'version'), ('version = true', 'version'),
            ('version = 2', 'version'), ('version = 1\n[dynammic]', 'Unknown'),
            ('version = 1\n[scenario]\nmaze_row = 3', 'maze_row'),
            ('version = 1\n[scenario]\nmaze_rows = true', 'integer'),
            ('version = 1\n[scenario]\nwidth = "2"', 'finite number'),
            ('version = 1\n[scenario]\nwidth = nan', 'finite number'),
            ('version = 1\n[scenario]\nmaze = 1', 'boolean'),
            ('version = 1\n[scenario]\ncorridor = [[2, 0], [1]]', 'pairs'),
            ('version = 1\n[run]\ntrust_package = true', 'trust_package'),
            ('version = 1\n[scenario]\nrobot = "simple_robot"\n[run]\nrobot = "simple_robot"', 'only once'),
            ('version = 1\n[scenario]\nmaze = true\ndungeon = true', 'only one'),
            ('version = 1\nrun = []', 'table'),
            ('version = 1\n[output]\nsave = "yes"', 'boolean'),
            ('version = [', 'Cannot read'),
        )
        for source, error in invalid:
            with self.subTest(source=source):
                self.path.write_text(source)
                with self.assertRaisesRegex(ValueError, error):
                    load_config(self.path)
        with self.assertRaisesRegex(ValueError, 'Cannot read'):
            load_config(self.root/'absent.toml')
        with self.assertRaisesRegex(ValueError, '.toml'):
            load_config(self.root/'config.json')

    def test_corridor_array_and_domain_validation(self):
        self.path.write_text('version = 1\n[scenario]\ncorridor = [[4, 0], [3, 90]]\nwidth = 1.2')
        self.assertEqual(create_scenario(self.path).scenario.corridors[1].turn, 90)
        self.path.write_text('version = 1\n[scenario]\nwidth = -1')
        with self.assertRaises(ValueError):
            create_scenario(self.path)

    def test_cli_requires_config_and_exports_from_file(self):
        for command in ('generate', 'scenario', 'run', 'preview'):
            code, message = self.invoke(command)
            self.assertEqual(code, 1)
            self.assertIn('--config', message)
        code, message = self.invoke('generate', '--config', str(self.path))
        self.assertEqual(code, 0, message)
        self.assertTrue((self.root/'scene.xml').is_file())
        code, message = self.invoke('scenario', '--config', str(self.path))
        self.assertEqual(code, 0, message)
        self.assertTrue((self.root/'scenario.json').is_file())
        self.assertEqual(self.invoke('validate', str(self.path))[0], 0)

    def test_explicit_overrides_include_default_values_and_source_replacement(self):
        args = cli.parser().parse_args(['run', '--config', str(self.path), '--simulation-speed', '1'])
        self.assertEqual(cli._configured_options(args, run=True).simulation_speed, 1)
        args = cli.parser().parse_args(['scenario','--config',str(self.path),'--loop','circle','--radius','5'])
        # Other file settings remain: maze-only fields cannot configure a loop.
        with self.assertRaisesRegex(ValueError, 'Maze settings'):
            cli.selected_preset(args)
        defaults = self.root/'defaults.toml'; defaults.write_text('version = 1')
        args = cli.parser().parse_args(['scenario','--config',str(defaults),'--loop','circle','--radius','5'])
        preset = cli.selected_preset(args)
        self.assertTrue(preset.scenario.closed)
        self.assertEqual(preset.scenario.radius, 5)
        args = cli.parser().parse_args(['run','--config',str(self.path),'--no-auto-follow'])
        # A* with disabled driving is invalid, not silently ignored.
        with self.assertRaises(ValueError):
            cli.worker_request(args)
        output = self.root/'override.xml'
        code, message = self.invoke('generate','--config',str(self.path),'--output',str(output))
        self.assertEqual(code, 0, message)
        self.assertTrue(output.exists())

    def test_interactive_help_and_file_workflow(self):
        shell = cli.SimulationShell()
        output = io.StringIO()
        with redirect_stdout(output), redirect_stderr(output):
            shell.do_help('generate')
            shell.default(f'generate --config "{self.path}"')
        self.assertIn('--config', output.getvalue())
        self.assertTrue((self.root/'scene.xml').exists())


class GuiConfigurationTests(unittest.TestCase):
    def test_optional_import_uses_shared_settings_without_execution(self):
        from PySide6.QtWidgets import QApplication, QMessageBox
        from navprobe.ui.editor import ScenarioWindow
        app = QApplication.instance() or QApplication([])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'experiment.toml'; path.write_text(MAZE)
            window = ScenarioWindow(directory)
            try:
                window.apply_config(path)
                self.assertEqual(window.current_category, 'mazes')
                self.assertEqual(window.scenario(), create_scenario(path).scenario)
                self.assertEqual(window.simulation_speed.value(), 3.)
                with patch.object(window.process,'start') as start, patch.object(QMessageBox,'warning') as warning:
                    window.launch()
                    self.assertFalse(warning.called, warning.call_args_list)
                    start.assert_called_once()
                    arguments = window.process.arguments()
                    self.assertEqual(arguments[arguments.index('--navigation') + 1], 'auto')
                    from navprobe.assets import controller_mode
                    self.assertEqual(controller_mode(window.robot_path.text(), window.scenario()), 'astar')
                self.assertFalse((Path(directory)/'scene.xml').exists())
                self.assertFalse((Path(directory)/'scenario.json').exists())
                # Schema/preparation failures leave the current scenario unchanged.
                before = window.scenario()
                path.write_text('version = 1\n[scenario]\nwidth = -1')
                with self.assertRaises(ValueError):
                    window.apply_config(path)
                self.assertEqual(window.scenario(), before)
            finally:
                window.dirty = False;window.close();window.deleteLater();app.processEvents()
