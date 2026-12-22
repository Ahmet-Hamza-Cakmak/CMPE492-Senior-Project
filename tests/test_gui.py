import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication, QMessageBox
from PySide6.QtCore import QProcess, Qt
from PySide6.QtTest import QTest

from navprobe.ui.editor import ScenarioWindow
from navprobe.scenarios.library import discover_presets


class EditorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.window = ScenarioWindow(self.directory.name)

    def tearDown(self):
        self.window.dirty = False
        self.window.close()
        self.window.deleteLater()
        self.app.processEvents()
        self.directory.cleanup()

    def test_scenic_sample_loads_editable_corridors_from_loop_category(self):
        from navprobe import Corridor, Scenario
        from navprobe.scenarios.library import ScenarioPreset
        preset = ScenarioPreset("Scenic sample", "Flat sampled corridors", Scenario((Corridor(3), Corridor(2, 45)), width=1.2))
        self.window.category_choice.setCurrentIndex(self.window.category_choice.findData("loops"))
        with patch('navprobe.ui.editor.QInputDialog.getInt', return_value=(7, True)), \
             patch('navprobe.scenarios.scenic_adapter.sample_scenic', return_value=preset) as sample:
            self.window.scenic_button.click()
        sample.assert_called_once_with(seed=7)
        self.assertEqual(self.window.category_choice.currentData(), 'corridors')
        from navprobe import prepare_scenario, example_robot
        self.assertEqual(self.window.scenario(), prepare_scenario(preset.scenario, robot_path=example_robot())[0])
        self.assertTrue(self.window.dirty)
        self.assertEqual(self.window.preview.scenario, self.window.scenario())

    def test_scenic_sampling_failure_preserves_current_scenario(self):
        original = self.window.scenario()
        with patch('navprobe.ui.editor.QInputDialog.getInt', return_value=(7, True)), \
             patch('navprobe.scenarios.scenic_adapter.sample_scenic', side_effect=ValueError('Missing optional Scenic')), \
             patch.object(QMessageBox, 'warning') as warning:
            self.window.scenic_button.click()
        warning.assert_called_once()
        self.assertEqual(self.window.scenario(), original)

    def test_automatic_footprint_and_manual_override_match_cli(self):
        from navprobe import estimate_robot_footprint, example_robot
        from navprobe import cli
        from contextlib import redirect_stderr
        import io
        inferred = estimate_robot_footprint(example_robot())
        self.assertTrue(self.window.automatic_footprint.isChecked())
        self.assertFalse(self.window.object_fields["robot_radius"].isEnabled())
        self.assertAlmostEqual(self.window.scenario().objects.robot_radius, inferred.radius)
        self.assertIn("Effective radius", self.window.footprint_note.text())
        self.window.automatic_footprint.setChecked(False)
        self.window.object_fields["robot_radius"].setText("0.2")
        self.assertEqual(self.window.scenario().objects.robot_radius, .2)
        with redirect_stderr(io.StringIO()):
            preset = cli.selected_preset(cli.parser().parse_args(['scenario', '--robot', 'simple_robot', '--robot-radius', '.2']))
        self.assertEqual(self.window.scenario().objects.robot_radius, preset.scenario.objects.robot_radius)

    def test_large_robot_disables_launch_for_narrow_track(self):
        self.window.robot_choice.setCurrentIndex(1)
        self.assertFalse(self.window.launch_button.isEnabled())
        self.assertIn("Enlarge passages", self.window.status.text())
        self.window.width.setText("1.2")
        self.assertTrue(self.window.launch_button.isEnabled())

    def test_generation_failure_has_error_frame_until_parameters_are_corrected(self):
        self.window.category_choice.setCurrentIndex(self.window.category_choice.findData('dungeons'))
        self.window.dungeon_fields['map_width'].setText('10')
        self.window.dungeon_fields['map_height'].setText('10')
        self.assertEqual(self.window.status.property('severity'), 'error')
        self.assertTrue(self.window.status.text().startswith('Error: '))
        self.assertIn('Requested room count does not fit', self.window.status.text())
        self.assertFalse(self.window.launch_button.isEnabled())
        self.assertIsNone(self.window.preview.scenario)
        self.window.dungeon_fields['map_width'].setText('200')
        self.window.dungeon_fields['map_height'].setText('200')
        self.assertEqual(self.window.status.property('severity'), 'info')
        self.assertFalse(self.window.status.text().startswith('Error: '))
        self.assertTrue(self.window.launch_button.isEnabled())
        self.assertIsNotNone(self.window.preview.scenario)

    def test_obstacle_sections_toggle_with_keyboard_and_preserve_parameters(self):
        self.window.show()
        self.app.processEvents()
        for section, field, value in ((self.window.static_section, self.window.object_fields['max_size'], '0.8'),
                                      (self.window.dynamic_section, self.window.dynamic_fields['max_speed'], '0.9')):
            with self.subTest(section=section.title):
                self.assertTrue(section.content.isHidden())
                self.window.centralWidget().ensureWidgetVisible(section.header)
                section.header.setFocus()
                QTest.keyClick(section.header, Qt.Key.Key_Space)
                self.app.processEvents()
                self.assertFalse(section.content.isHidden())
                field.setText(value)
                QTest.mouseClick(section.header, Qt.MouseButton.LeftButton)
                self.app.processEvents()
                self.assertTrue(section.content.isHidden())
                self.assertEqual(field.text(), value)

    def test_obstacle_notes_fit_after_resizing_and_font_changes(self):
        from PySide6.QtCore import QPoint
        from PySide6.QtWidgets import QLabel
        from navprobe.ui.editor import STYLE
        self.window.static_section.set_expanded(True)
        self.window.dynamic_section.set_expanded(True)
        self.window.show()
        for font_size, width in ((13, 1600), (18, 930), (18, 1600), (13, 1120)):
            with self.subTest(font_size=font_size, width=width):
                self.window.setStyleSheet(STYLE.replace('font-size: 13px', f'font-size: {font_size}px'))
                self.window.resize(width, 820)
                for _ in range(4):
                    self.app.processEvents()
                for note in (self.window.footprint_note, self.window.object_note, self.window.dynamic_note):
                    measure = QLabel(note.text())
                    measure.setFont(note.font())
                    measure.setWordWrap(True)
                    required_height = measure.heightForWidth(note.width())
                    self.assertGreaterEqual(note.height(), required_height, note.text())
                bottom = self.window.object_note.mapTo(self.window, QPoint(0, self.window.object_note.height())).y()
                next_top = self.window.dynamic_section.mapTo(self.window, QPoint(0, 0)).y()
                self.assertLessEqual(bottom, next_top)

    def test_astar_and_playback_options_reach_worker(self):
        self.window.category_choice.setCurrentIndex(self.window.category_choice.findData('dungeons'))
        self.window.grid_resolution.setValue(.2)
        self.window.navigation_clearance.setValue(.35)
        self.window.simulation_speed.setValue(5)
        with patch.object(self.window.process, 'start') as start:
            self.window.launch()
            start.assert_called_once()
        arguments=self.window.process.arguments()
        self.assertEqual(arguments[arguments.index('--navigation')+1],'auto')
        self.assertEqual(arguments[arguments.index('--simulation-speed')+1],'5.0')
        self.assertEqual(arguments[arguments.index('--grid-resolution')+1],'0.2')
        self.assertEqual(arguments[arguments.index('--navigation-clearance')+1],'0.35')
        self.assertEqual(json.loads(self.window.pending_scenario)['type'],'dungeon')

    def test_robot_selection_uses_matching_controller_without_navigation_selector(self):
        from navprobe.assets import EXAMPLES, controller_mode, example_for_path
        self.assertFalse(hasattr(self.window, 'navigation_choice'))
        self.window.category_choice.setCurrentIndex(self.window.category_choice.findData('dungeons'))
        for key, mode in (('simple_robot', 'astar'), ('google_robot', 'line'),
                          ('tiago_robot', 'dwa'), ('tiago_predictive_robot', 'dwa')):
            with self.subTest(robot=key):
                example = next(item for item in EXAMPLES if item.key == key)
                self.window.robot_choice.setCurrentIndex(self.window.robot_choice.findData(str(example.path)))
                with patch.object(self.window.process, 'start') as start, \
                     patch.object(QMessageBox, 'warning') as warning:
                    self.window.launch()
                    warning.assert_not_called()
                    start.assert_called_once()
                arguments = self.window.process.arguments()
                path = arguments[arguments.index('--robot') + 1]
                self.assertEqual(example_for_path(path), example)
                self.assertEqual(arguments[arguments.index('--navigation') + 1], 'auto')
                self.assertEqual(controller_mode(path, self.window.scenario()), mode)

    def test_planning_settings_follow_robot_and_automatic_driving(self):
        from navprobe.assets import EXAMPLES
        self.assertFalse(self.window.grid_resolution.isEnabled())  # Empty corridor uses line following.
        self.window.category_choice.setCurrentIndex(self.window.category_choice.findData('dungeons'))
        self.assertTrue(self.window.grid_resolution.isEnabled())
        self.window.grid_resolution.setValue(.2)
        self.window.navigation_clearance.setValue(.5)
        google = next(item for item in EXAMPLES if item.key == 'google_robot')
        self.window.robot_choice.setCurrentIndex(self.window.robot_choice.findData(str(google.path)))
        self.assertFalse(self.window.grid_resolution.isEnabled())
        self.assertFalse(self.window.navigation_clearance.isEnabled())
        with patch.object(self.window.process, 'start') as start, \
             patch.object(QMessageBox, 'warning') as warning:
            self.window.launch()
            warning.assert_not_called()
            start.assert_called_once()
        self.assertNotIn('--grid-resolution', self.window.process.arguments())
        self.assertNotIn('--navigation-clearance', self.window.process.arguments())
        self.window.robot_choice.setCurrentIndex(0)
        self.assertTrue(self.window.grid_resolution.isEnabled())
        self.assertEqual(self.window.grid_resolution.value(), .2)
        self.assertEqual(self.window.navigation_clearance.value(), .5)
        self.window.auto_follow.setChecked(False)
        self.assertFalse(self.window.grid_resolution.isEnabled())
        with patch.object(self.window.process, 'start') as start:
            self.window.launch()
            start.assert_called_once()
        self.assertNotIn('--auto-follow', self.window.process.arguments())
        self.assertNotIn('--navigation', self.window.process.arguments())

    def test_toml_matching_navigation_loads_and_launches_automatically(self):
        path = Path(self.directory.name) / 'automatic.toml'
        for robot, navigation in (('simple_robot', 'astar'), ('tiago_robot', 'dwa'),
                                  ('tiago_predictive_robot', 'dwa')):
            with self.subTest(robot=robot):
                path.write_text(f'''version = 1
[scenario]
maze = true
maze_rows = 2
maze_columns = 2
width = 2.5
[run]
robot = "{robot}"
navigation = "{navigation}"
''')
                self.window.apply_config(path)
                with patch.object(self.window.process, 'start') as start, \
                     patch.object(QMessageBox, 'warning') as warning:
                    self.window.launch()
                    warning.assert_not_called()
                    start.assert_called_once()
                arguments = self.window.process.arguments()
                self.assertEqual(arguments[arguments.index('--navigation') + 1], 'auto')

    def test_toml_navigation_override_is_not_silently_changed(self):
        path = Path(self.directory.name) / 'override.toml'
        path.write_text('''version = 1
[scenario]
maze = true
maze_rows = 2
maze_columns = 2
[run]
robot = "simple_robot"
navigation = "line"
''')
        original = self.window.scenario()
        with self.assertRaisesRegex(ValueError, "GUI selects navigation automatically.*CLI or Python API"):
            self.window.apply_config(path)
        self.assertEqual(self.window.scenario(), original)
        # The same explicit override remains valid through the shared library service.
        from navprobe import prepare_run
        self.assertEqual(prepare_run(path).options.navigation, 'line')

    def test_full_zip_without_manifest_launches_as_script(self):
        from zipfile import ZipFile
        archive_path = Path(self.directory.name) / "whatever.zip"
        with ZipFile(archive_path, 'w') as archive:
            archive.writestr("arbitrary/python/main.py", "raise RuntimeError('Do not execute in editor')")
            archive.writestr("arbitrary/scenes/circuit.xml", "<mujoco/>")
        self.window.source_choice.setCurrentIndex(self.window.source_choice.findData("full"))
        self.window.package_path.setText(str(archive_path))
        self.window.menagerie_path.setText("")
        with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Yes), \
             patch.object(self.window.process, "start") as start:
            self.window.launch()
            start.assert_called_once()
        self.assertIn("--run-directory", self.window.process.arguments())
        self.assertEqual(self.window.pending_scenario, b"")
        self.assertIsNotNone(self.window.last_run_directory)

    def test_package_approval_payload_and_switching(self):
        from test_experiments import make_zip
        package = make_zip(Path(self.directory.name) / "robot.zip")
        self.window.source_choice.setCurrentIndex(self.window.source_choice.findData("robot"))
        self.window.package_path.setText(str(package))
        self.assertTrue(self.window.robot_card.isHidden())
        self.assertFalse(self.window.scenario_card.isHidden())
        self.window.terrain_mode.setCurrentIndex(1)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Cancel), \
             patch.object(self.window.process, "start") as start:
            self.window.launch()
            start.assert_not_called()
        with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Yes), \
             patch.object(self.window.process, "start") as start:
            self.window.launch()
            start.assert_called_once()
        self.assertIn("--package", self.window.process.arguments())
        self.assertIn("--approved-sha256", self.window.process.arguments())
        self.assertNotIn("--auto-follow", self.window.process.arguments())
        self.assertEqual(json.loads(self.window.pending_scenario)["terrain"]["mode"], "waves")
        self.window.source_choice.setCurrentIndex(self.window.source_choice.findData("full"))
        with patch.object(QMessageBox, "warning") as warning, \
             patch.object(QMessageBox, "question") as question, \
             patch.object(self.window.process, "start") as start:
            self.window.launch()
            warning.assert_called_once()
            question.assert_not_called()
            start.assert_not_called()
        make_zip(package, "full")
        with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Yes), \
             patch.object(self.window.process, "start"):
            self.window.launch()
        self.assertEqual(self.window.pending_scenario, b"")
        self.window.source_choice.setCurrentIndex(0)
        self.assertEqual(self.window.scenario().terrain.mode, "waves")
        self.assertFalse(self.window.robot_card.isHidden())

    def test_imported_scene_mode_and_return_to_generated(self):
        original = self.window.scenario()
        self.window.source_choice.setCurrentIndex(1)
        self.assertFalse(self.window.launch_button.isEnabled())
        self.assertTrue(self.window.robot_card.isHidden())
        scene = Path(self.directory.name) / "scene.xml"
        scene.write_text('<mujoco><worldbody><geom type="plane" size="2 2 .1"/></worldbody></mujoco>')
        self.window.scene_path.setText(str(scene))
        self.assertTrue(self.window.launch_button.isEnabled())
        with patch.object(self.window.process, "start"):
            self.window.launch()
        self.assertIn("--scene", self.window.process.arguments())
        self.assertNotIn("--auto-follow", self.window.process.arguments())
        self.assertNotIn("--robot", self.window.process.arguments())
        self.assertEqual(self.window.pending_scenario, b"")
        self.window.source_choice.setCurrentIndex(0)
        self.assertFalse(self.window.robot_card.isHidden())
        self.assertEqual(self.window.scenario(), original)
        with patch.object(self.window.process, "start"):
            self.window.launch()
        self.assertIn("--robot", self.window.process.arguments())
        self.assertIn("--auto-follow", self.window.process.arguments())

    def test_select_edit_validate_and_preserve_edits_on_cancel(self):
        self.window.preset_choice.setCurrentIndex(1)
        self.assertEqual(self.window.scenario().corridors[1].turn, 90)
        self.window.table.item(1, 0).setText("3.5")
        self.assertEqual(self.window.preview.scenario.corridors[1].length, 3.5)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Cancel):
            self.window.preset_choice.setCurrentIndex(2)
        self.assertEqual(self.window.preset_choice.currentIndex(), 1)
        self.assertEqual(self.window.scenario().corridors[1].length, 3.5)
        self.window.width.setText("invalid")
        self.assertFalse(self.window.launch_button.isEnabled())
        self.assertFalse(self.window.save_button.isEnabled())
        self.assertIsNone(self.window.preview.scenario)
        self.window.width.setText("0.8")
        self.assertTrue(self.window.launch_button.isEnabled())
        self.window.count.setValue(3)
        self.assertEqual(self.window.scenario().corridors[1].length, 3.5)
        self.assertEqual(len(self.window.scenario().corridors), 3)

    def test_save_and_discover_in_next_session(self):
        self.window.terrain_mode.setCurrentIndex(2)
        self.window.terrain_height.setValue(2.5)
        self.window.terrain_seed.setValue(17)
        self.assertTrue(self.window.terrain_seed.isEnabled())
        self.window.count.setValue(3)
        self.window.table.item(1, 1).setText("-45")
        expected = self.window.scenario()
        with patch.object(self.window.process, "start"):
            self.window.launch()
        self.assertEqual(json.loads(self.window.pending_scenario)["terrain"]["seed"], 17)
        with patch("navprobe.ui.editor.QInputDialog.getText", return_value=("My experiment", True)):
            self.window.save_scenario()
        entries, errors = discover_presets(self.directory.name)
        self.assertFalse(errors)
        self.assertEqual(entries[0][1].scenario, expected)
        reopened = ScenarioWindow(self.directory.name)
        try:
            reopened.preset_choice.setCurrentIndex(reopened.preset_choice.count() - 1)
            self.assertEqual(reopened.scenario(), expected)
        finally:
            reopened.close()

    def test_custom_model_disables_controller_and_launch_snapshot_is_current(self):
        self.window.robot_choice.setCurrentIndex(1)
        self.window.preset_choice.setCurrentIndex(3)
        self.window.width.setText("1.2")
        self.assertTrue(self.window.auto_follow.isChecked())
        with patch.object(self.window.process, "start"):
            self.window.launch()
        self.assertIn("--auto-follow", self.window.process.arguments())
        self.assertEqual(json.loads(self.window.pending_scenario)["corridors"][2]["turn"], -90)
        custom = Path(self.directory.name) / "robot.xml"
        custom.write_text('<mujoco><worldbody><body><geom type="sphere" size=".1"/></body></worldbody></mujoco>')
        self.window.robot_path.setText(str(custom))
        self.assertFalse(self.window.auto_follow.isEnabled())
        with patch.object(self.window.process, "start"):
            self.window.launch()
        self.assertNotIn("--auto-follow", self.window.process.arguments())

    def test_worker_error_returns_to_editor(self):
        custom = Path(self.directory.name) / "broken.xml"
        custom.write_text("not valid XML")
        self.window.robot_path.setText(str(custom))
        with patch.object(QMessageBox, "warning") as warning:
            self.window.launch()
            self.assertEqual(self.window.process.state(), QProcess.ProcessState.NotRunning)
            warning.assert_called_once()
            self.assertIn("Cannot inspect robot", str(warning.call_args))
            self.assertEqual(self.window.status.property('severity'), 'error')
            self.assertIn('Cannot inspect robot', self.window.status.text())
        self.assertFalse(self.window.launch_button.isEnabled())
        self.assertFalse(self.window.stop_button.isEnabled())

    def test_loop_category_edit_save_reload_and_switch_back(self):
        self.assertEqual(self.window.preset_choice.count(), 4)
        self.window.category_choice.setCurrentIndex(1)
        self.assertEqual(self.window.preset_choice.count(), 2)
        self.assertTrue(self.window.scenario().closed)
        self.assertTrue(self.window.table.isHidden())
        self.window.preset_choice.setCurrentIndex(1)
        self.assertEqual(self.window.scenario().shape, "figure_eight")
        self.window.radius.setText("4")
        with patch("navprobe.ui.editor.QInputDialog.getText", return_value=("Large eight", True)):
            self.window.save_scenario()
        with patch.object(self.window.process, "start"):
            self.window.launch()
        self.assertEqual(json.loads(self.window.pending_scenario)["type"], "loop")
        reopened = ScenarioWindow(self.directory.name)
        try:
            reopened.category_choice.setCurrentIndex(1)
            reopened.preset_choice.setCurrentIndex(2)
            self.assertEqual(reopened.scenario().radius, 4)
            reopened.category_choice.setCurrentIndex(0)
            self.assertFalse(reopened.scenario().closed)
            self.assertFalse(reopened.table.isHidden())
            self.assertEqual(reopened.preset_choice.count(), 4)
        finally:
            reopened.close()

    def test_keyboard_switching_updates_preview_and_launch_payload(self):
        self.window.show()
        for index in (1, 2, 3, 0, 3, 1):
            self.window.preset_choice.setFocus()
            QTest.keyClick(self.window.preset_choice, Qt.Key.Key_Home)
            for _ in range(index):
                QTest.keyClick(self.window.preset_choice, Qt.Key.Key_Down)
            self.app.processEvents()
            expected = self.window.preset_choice.itemData(index)
            from navprobe import prepare_scenario, example_robot
            self.assertEqual(self.window.preview.scenario, prepare_scenario(expected.scenario, robot_path=example_robot())[0])
            with patch.object(self.window.process, "start"):
                self.window.launch()
            self.assertEqual(json.loads(self.window.pending_scenario)["corridors"],
                             expected.to_dict()["corridors"])

    def test_switch_running_scenario_and_restart_sends_new_geometry(self):
        # Real worker processes exercise pipe reuse and stop/restart sequencing
        # without needing a display for MuJoCo's interactive viewer.
        original_start = self.window.process.start
        results = []

        def start_headless_worker():
            output = Path(self.directory.name) / f"run-{len(results)}.json"
            results.append(output)
            script = (
                "import json,sys,time; from pathlib import Path; "
                "from navprobe import Scenario,Corridor; "
                "p=json.load(sys.stdin); s=Scenario(tuple(Corridor(**c) for c in p['corridors'])); "
                "Path(sys.argv[1]).write_text(json.dumps(s.points())); time.sleep(20)"
            )
            self.window.process.setArguments(["-c", script, str(output)])
            original_start()

        def wait_for_output(path):
            deadline = time.monotonic() + 5
            while not path.exists() and time.monotonic() < deadline:
                QTest.qWait(10)
            self.assertTrue(path.exists())
            return json.loads(path.read_text())

        with patch.object(self.window.process, "start", side_effect=start_headless_worker), \
             patch.object(QMessageBox, "warning") as warning:
            self.window.launch()
            first = wait_for_output(results[0])
            self.window.preset_choice.setCurrentIndex(2)
            self.assertEqual(self.window.process.state(), QProcess.ProcessState.Running)
            self.assertTrue(self.window.launch_button.isEnabled())
            self.assertIn("Restart", self.window.launch_button.text())
            self.window.launch()
            second = wait_for_output(results[1])
            self.assertNotEqual(first, second)
            self.assertEqual(second[-1], [2.0, -2.0])
            self.window.stop_simulation()
            self.assertEqual(self.window.process.state(), QProcess.ProcessState.NotRunning)
            self.assertTrue(self.window.launch_button.isEnabled())
            warning.assert_not_called()
