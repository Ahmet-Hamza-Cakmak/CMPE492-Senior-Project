"""Report UC-01/02/03: real CLI processes and headless library consumers.

These exercise the checkout through public entry points, without mocking
generation, controllers or physics. Native interactive viewer UI is separate.
"""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import textwrap
import unittest
from zipfile import ZipFile

import mujoco


ROOT = Path(__file__).resolve().parents[1]
ROBOT = ROOT / 'src/navprobe/assets/simple_robot/robot.xml'

CONSUMER = '''
import json, sys
from navprobe import open_simulation
with open_simulation(sys.argv[1]) as session:
    while session.data.time < 35:
        session.step(50)
        if session.controller.follower.finished:
            break
    finished = session.controller.follower.finished
results = session.results.to_dict()
results['controller_finished'] = finished
results['viewer_imported'] = 'mujoco.viewer' in sys.modules
results['cli_imported'] = 'navprobe.cli' in sys.modules
print(json.dumps(results, allow_nan=False))
'''

CONTROLLER = '''
from pathlib import Path
from navprobe import Scenario, Corridor
from navprobe.assets.simple_robot.controller import LineFollower

class Controller:
    def reset(self, model, data, context):
        self.audit = Path(context.config['audit'])
        self.audit.write_text('reset\\n')
        scenario = context.scenario or Scenario((Corridor(1.2),), width=2)
        self.follower = LineFollower(model, scenario)
    def step(self, model, data, context):
        self.follower.update(data)
    def close(self):
        with self.audit.open('a') as stream:
            stream.write('close\\n')

def create_controller():
    return Controller()
'''


class ReportEndToEndTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.env = os.environ.copy()
        self.env.update(QT_QPA_PLATFORM='offscreen', MPLBACKEND='Agg',
                        XDG_DATA_HOME=str(self.root/'user-data'),
                        PYTHONDONTWRITEBYTECODE='1')
        # Test this checkout even when invoked with a non-editable installation.
        self.env['PYTHONPATH'] = os.pathsep.join(filter(None, (
            str(ROOT/'src'), self.env.get('PYTHONPATH'))))

    def process(self, arguments, *, code=0):
        result = subprocess.run([sys.executable, *arguments], cwd=self.root,
                                env=self.env, stdin=subprocess.DEVNULL,
                                capture_output=True, text=True, timeout=90)
        self.assertEqual(result.returncode, code, result.stdout+'\n'+result.stderr)
        return result

    def cli(self, *arguments, code=0):
        return self.process(['-m', 'navprobe', *map(str, arguments)], code=code)

    def test_uc01_all_layout_families_export_and_validate_in_fresh_processes(self):
        """1.1.1.1/3/6, 1.2.1.2/3, 1.2.2.2: TOML to portable XML/JSON."""
        layouts = {
            'corridor': 'corridor = [[3,0], [2,90]]',
            'loop': 'loop = "circle"\nradius = 5.0',
            'dungeon': 'dungeon = true\nrooms = 4\nroom_shape = "circular"',
            **{f'maze-{algorithm}': 'maze = true\nmaze_rows = 3\nmaze_columns = 4\n'
               f'maze_algorithm = "{algorithm}"\ncell_size = 3.0'
               for algorithm in ('dfs', 'prim', 'growing-tree')},
        }
        for name, layout in layouts.items():
            with self.subTest(layout=name):
                config = self.root/f'{name}.toml'
                config.write_text('version = 1\n[scenario]\nwidth = 2.0\n'+layout+
                                  f'\n[output]\nxml = "{name}.xml"\njson = "{name}.json"\n')
                self.cli('generate', '--config', config)
                self.cli('scenario', '--config', config)
                xml, saved = self.root/f'{name}.xml', self.root/f'{name}.json'
                model = mujoco.MjModel.from_xml_path(str(xml))
                self.assertGreater(model.ngeom, 0)
                self.assertEqual(model.nu, 0)  # Environment export adds no robot.
                self.cli('validate', xml)
                self.cli('validate', saved)
                payload = json.loads(saved.read_text())
                self.assertEqual(payload.get('type', 'corridor'), 'maze' if name.startswith('maze') else name)
                original = xml.read_bytes()
                self.cli('generate', '--config', config, code=1)
                self.assertEqual(xml.read_bytes(), original)
        self.assertFalse((self.root/'user-data').exists())

    def test_uc02_three_supported_inputs_drive_and_return_measurements(self):
        """1.1.2.1, 1.1.4.2, 1.2.3.1/5: supplied full/robot ZIP and built-in."""
        for mode in ('builtin', 'robot', 'full'):
            with self.subTest(mode=mode):
                folder = self.root/mode
                folder.mkdir()
                config = folder/'run.toml'
                header = 'version = 1\n'
                if mode != 'full':
                    header += '[scenario]\ncorridor = [[1.2,0]]\nwidth = 2.0\n'
                if mode == 'builtin':
                    run = 'robot = "simple_robot"'
                else:
                    audit = folder/'lifecycle.txt'
                    model_xml = ROBOT.read_text()
                    if mode == 'full':
                        model_xml = model_xml.replace('</worldbody>',
                            '<geom name="environment_ground" type="plane" size="10 10 .1"/>'
                            '</worldbody>')
                    manifest = {'version': 1, 'name': 'Report workflow', 'mode': mode,
                                'controller': 'controller.py',
                                'robot' if mode == 'robot' else 'scene': 'model.xml',
                                'config': {'audit': str(audit)}}
                    archive = folder/'experiment.zip'
                    with ZipFile(archive, 'w') as zipped:
                        zipped.writestr('experiment.json', json.dumps(manifest))
                        zipped.writestr('model.xml', model_xml)
                        zipped.writestr('controller.py', textwrap.dedent(CONTROLLER))
                    self.cli('validate', archive)
                    self.assertFalse(audit.exists())  # Inspection doesn't execute code.
                # Trust is an explicit API argument, never a persistent TOML flag.
                if mode != 'builtin':
                    run = 'package = "experiment.zip"'
                config.write_text(header+'[run]\n'+run+'\n')
                consumer = CONSUMER if mode == 'builtin' else CONSUMER.replace(
                    'open_simulation(sys.argv[1])', 'open_simulation(sys.argv[1], trust_package=True)')
                result = json.loads(self.process(['-c', textwrap.dedent(consumer), str(config)]).stdout)
                self.assertTrue(result['controller_finished'])
                self.assertEqual(result['status'], 'closed')
                self.assertEqual(result['collision_count'], 0)
                self.assertGreater(result['robot']['x'], 1.1)
                self.assertFalse(result['viewer_imported'])
                self.assertFalse(result['cli_imported'])
                if mode == 'full':
                    self.assertIsNone(result['goal_reached'])
                    self.assertIsNone(result['time_to_goal'])
                else:
                    self.assertTrue(result['goal_reached'])
                    self.assertGreater(result['time_to_goal'], 0)
                if mode != 'builtin':
                    self.assertEqual(audit.read_text().splitlines(), ['reset', 'close'])
        self.assertFalse((self.root/'user-data').exists())

    @unittest.skipUnless(importlib.util.find_spec('scenic'), 'Requires Scenic')
    def test_uc01_to_uc03_populated_maze_cli_export_consumed_by_library(self):
        """1.1.1.4/6, 1.2.1.4, 1.2.3.2/5: concrete populations survive process boundary."""
        config = self.root/'population.toml'
        config.write_text('''version = 1
[scenario]
maze = true
maze_algorithm = "dfs"
maze_rows = 3
maze_columns = 3
cell_size = 4.0
width = 3.0
layout_seed = 7
static_objects = 3
object_seed = 7
dynamic_objects = 4
dynamic_seed = 7
dynamic_controller = "mixed"
[output]
json = "frozen.json"
''')
        self.cli('scenario', '--config', config)
        payload = json.loads((self.root/'frozen.json').read_text())
        self.assertEqual(len(payload['static_objects']), 3)
        self.assertEqual(len(payload['dynamic_objects']), 4)
        consumer = '''
import json
from navprobe import open_simulation
with open_simulation(scenario='frozen.json', robot='tiago_robot', auto_follow=False) as session:
    initial = session.observation
    session.step(100)
    final = session.observation
    assert len(final.dynamic_obstacles) == 4
    assert any(a.position != b.position for a,b in zip(initial.dynamic_obstacles, final.dynamic_obstacles))
    assert session.monitoring.time_to_goal is None
    session.reset()
    assert session.observation == initial
print(json.dumps({'agents': 4, 'reset': True}))
'''
        result = self.process(['-c', textwrap.dedent(consumer)])
        self.assertEqual(json.loads(result.stdout), {'agents': 4, 'reset': True})
        self.assertEqual({p.name for p in self.root.iterdir()}, {'population.toml', 'frozen.json'})

    def test_uc01_invalid_input_has_nonzero_exit_and_no_artifacts(self):
        """1.2.1.5, 1.2.4.7: user error is not accepted as a successful test run."""
        config = self.root/'invalid.toml'
        config.write_text('version = 1\n[scenario]\nmaze = true\nwidth = -1\n')
        result = self.cli('generate', '--config', config, code=1)
        self.assertIn('width', (result.stdout+result.stderr).lower())
        self.assertNotIn('Traceback', result.stdout+result.stderr)
        self.assertEqual({p.name for p in self.root.iterdir()}, {'invalid.toml'})
