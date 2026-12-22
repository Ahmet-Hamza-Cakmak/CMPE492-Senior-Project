"""Report UC-01--03 through mouse/keyboard interaction with the real Qt editor.

Qt widgets, signals, process pipes, and managed MuJoCo physics are real. Worker
launches substitute a headless Python script for the production viewer worker;
these tests do not claim to exercise an actual desktop or the viewer window.
"""

import json
import os
from pathlib import Path
import tempfile
import textwrap
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QProcess, QTimer, Qt
from PySide6.QtTest import QSignalSpy, QTest
from PySide6.QtWidgets import QApplication, QInputDialog, QLineEdit, QMessageBox

from navprobe.scenarios.library import discover_presets
from navprobe.ui.editor import ScenarioWindow


class GuiWorkflowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.delay_ms = int(os.environ.get("NAVPROBE_GUI_TEST_DELAY_MS", "0"))
        if not 0 <= cls.delay_ms <= 5000:
            raise ValueError("NAVPROBE_GUI_TEST_DELAY_MS must be an integer from 0 to 5000.")

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.window = ScenarioWindow(self.root / "library")
        if self.delay_ms:
            self.window.setWindowTitle("GUI test: " + self._testMethodName)
        self.window.show()
        self.app.processEvents()
        self.pause()

    def tearDown(self):
        self.pause()  # Keep the last state visible in optional demonstration mode.
        # A failed assertion must never leave a child or a modal dialog running.
        dialog = self.app.activeModalWidget()
        if dialog is not None:
            dialog.reject()
        if self.window.process.state() != QProcess.ProcessState.NotRunning:
            self.window.stop_simulation()
        self.window.dirty = False
        self.window.close()
        self.window.deleteLater()
        self.app.processEvents()
        self.directory.cleanup()

    def pause(self):
        if self.delay_ms:
            QTest.qWait(self.delay_ms)  # Process Qt events while slowing the demo.

    def visible(self, widget):
        self.window.centralWidget().ensureWidgetVisible(widget)
        self.app.processEvents()
        return widget

    def click(self, widget):
        self.assertTrue(widget.isEnabled())
        self.visible(widget)
        self.pause()
        QTest.mouseClick(widget, Qt.MouseButton.LeftButton)
        self.app.processEvents()
        self.pause()

    def write(self, widget, value):
        self.click(widget)
        QTest.keyClick(widget, Qt.Key.Key_A, Qt.KeyboardModifier.ControlModifier)
        QTest.keyClicks(widget, str(value))
        QTest.keyClick(widget, Qt.Key.Key_Tab)
        self.app.processEvents()
        self.pause()

    def select(self, widget, value):
        index = widget.findData(value)
        self.assertGreaterEqual(index, 0)
        self.visible(widget).setFocus()
        QTest.keyClick(widget, Qt.Key.Key_Home)
        for _ in range(index):
            QTest.keyClick(widget, Qt.Key.Key_Down)
        self.app.processEvents()
        self.assertEqual(widget.currentData(), value)
        self.pause()

    def wait_until(self, condition, explanation, timeout=15):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertTrue(condition(), explanation)

    def headless_worker(self, *, outcome="hold", received=None):
        """Keep actual QProcess transport and physics with a test worker.

        The child reads the editor's real stdin payload and publishes actual
        SimulationSession snapshots. Its robot/control settings are fixed;
        production worker arguments and dispatch are covered by separate tests.
        """
        script = textwrap.dedent("""\
            import json, sys, time
            from pathlib import Path
            from navprobe import open_simulation
            from navprobe.scenarios.library import parse_preset

            payload = json.load(sys.stdin)
            Path(sys.argv[1]).write_text(json.dumps(payload), encoding="utf-8")
            def report(snapshot):
                print("NAVPROBE_MONITOR " + json.dumps(snapshot.to_dict()), flush=True)

            with open_simulation(scenario=parse_preset(payload), robot="simple_robot",
                                 auto_follow=False) as session:
                # Include unrelated and partial lines to exercise real pipe parsing.
                print("worker initialising", flush=True)
                sys.stdout.write("NAVPROBE_MON"); sys.stdout.flush()
                time.sleep(.02)
                session.step(25)
                encoded = json.dumps(session.monitoring.to_dict())
                sys.stdout.write("ITOR " + encoded + "\\n"); sys.stdout.flush()
                if sys.argv[2] == "error":
                    raise RuntimeError("deliberate workflow-test worker failure")
                if sys.argv[2] == "hold":
                    while True:
                        session.step(25)
                        report(session.monitoring)
                        time.sleep(.02)
            report(session.results)
            """)
        original_start = self.window.process.start
        records = received if received is not None else []

        def start():
            target = self.root / f"received-{len(records)}.json"
            records.append(target)
            self.window.process.setArguments(["-u", "-c", script, str(target), outcome])
            original_start()

        return patch.object(self.window.process, "start", side_effect=start)

    def test_uc01_keyboard_maze_validation_and_real_save_dialog(self):
        """1.1.1.3/.6, 1.2.2.1, 2.1.1.2: invalid edits recover and save."""
        self.select(self.window.category_choice, "mazes")
        self.select(self.window.maze_algorithm, "growing-tree")
        self.write(self.window.maze_fields["rows"], "3")
        self.write(self.window.maze_fields["columns"], "4")
        self.write(self.window.width, "invalid")
        self.assertIsNone(self.window.preview.scenario)
        self.assertFalse(self.window.launch_button.isEnabled())
        self.assertFalse(self.window.save_button.isEnabled())
        self.assertTrue(self.window.status.text())
        self.write(self.window.width, "2")
        self.assertTrue(self.window.launch_button.isEnabled())
        self.assertEqual(self.window.preview.scenario.rows, 3)
        self.assertEqual(self.window.preview.scenario.columns, 4)
        self.assertEqual(self.window.preview.scenario.algorithm, "growing-tree")
        expected = self.window.preview.scenario

        dialogs = []

        def name_scenario():
            dialog = self.app.activeModalWidget()
            dialogs.append(isinstance(dialog, QInputDialog))
            if isinstance(dialog, QInputDialog):
                line = dialog.findChild(QLineEdit)
                self.pause()
                QTest.keyClicks(line, "Keyboard maze")
                self.pause()
                QTest.keyClick(line, Qt.Key.Key_Return)

        # This uses the real modal dialog rather than stubbing getText().
        self.visible(self.window.save_button)
        watchdog = QTimer(self.window)
        watchdog.setSingleShot(True)
        watchdog.timeout.connect(lambda: self.app.activeModalWidget().reject()
                                 if self.app.activeModalWidget() is not None else None)
        watchdog.start(max(5000, 4*self.delay_ms+1000))
        QTimer.singleShot(0, name_scenario)
        try:
            QTest.mouseClick(self.window.save_button, Qt.MouseButton.LeftButton)
        finally:
            watchdog.stop()
        self.app.processEvents()
        self.assertEqual(dialogs, [True])
        saved, failures = discover_presets(self.root / "library")
        self.assertFalse(failures)
        self.assertEqual(len(saved), 1)
        self.assertEqual(saved[0][1].name, "Keyboard maze")
        self.assertEqual(saved[0][1].scenario, expected)
        self.assertIn("Saved to", self.window.status.text())
        self.assertEqual(self.window.process.state(), QProcess.ProcessState.NotRunning)

    def test_uc01_population_fields_select_mixed_motion_and_validate_durations(self):
        """1.1.1.4, 1.2.1.1/.5: user input configures both population stages."""
        self.write(self.window.width, "4")
        # The first corridor is edited through the table's real delegate.
        table = self.visible(self.window.table)
        index = table.model().index(0, 0)
        rectangle = table.visualRect(index)
        QTest.mouseClick(table.viewport(), Qt.MouseButton.LeftButton,
                        pos=rectangle.center())
        self.wait_until(lambda: table.currentIndex() == index,
                        "The corridor cell was not selected by the mouse click")
        QTest.keyClick(table, Qt.Key.Key_F2)
        # Wayland may not grant global keyboard focus immediately. The delegate
        # editor belongs to this viewport even when QApplication.focusWidget()
        # returns None, so wait for that actual editor instead.
        def editors():
            return [child for child in table.viewport().findChildren(QLineEdit)
                    if child.isVisible()]
        self.wait_until(lambda: bool(editors()),
                        "F2 did not open the corridor cell editor")
        editor = editors()[0]
        self.pause()
        QTest.keyClick(editor, Qt.Key.Key_A, Qt.KeyboardModifier.ControlModifier)
        QTest.keyClicks(editor, "12")
        QTest.keyClick(editor, Qt.Key.Key_Return)
        self.wait_until(lambda: table.item(0, 0).text() == "12",
                        "The edited corridor length was not committed")
        self.click(self.window.static_section.header)
        self.click(self.window.dynamic_section.header)
        self.select(self.window.dynamic_controller, "mixed")
        self.write(self.window.object_fields["count"], "1")
        self.write(self.window.dynamic_fields["count"], "2")
        scenario = self.window.preview.scenario
        self.assertIsNotNone(scenario)
        self.assertEqual(len(scenario.static_objects), 1)
        self.assertEqual(len(scenario.dynamic_objects), 2)
        self.assertEqual(scenario.dynamics.controller, "mixed")
        self.assertLessEqual({obj.controller for obj in scenario.dynamic_objects},
                             {"bounce", "go-stop"})
        for section, count in ((self.window.static_section, "1 box"),
                               (self.window.dynamic_section, "2 moving cylinders")):
            self.assertIn(count, section.header.text())
            self.click(section.header)
            self.assertTrue(section.content.isHidden())
            self.assertEqual(self.window.preview.scenario, scenario)
            self.click(section.header)
            self.assertFalse(section.content.isHidden())
            self.assertEqual(self.window.preview.scenario, scenario)
        self.write(self.window.dynamic_fields["stop_min"], "3")
        self.assertFalse(self.window.launch_button.isEnabled())
        self.assertIn("minimum duration", self.window.status.text())
        self.assertEqual(self.window.status.property("severity"), "error")
        self.write(self.window.dynamic_fields["stop_min"], ".5")
        self.assertTrue(self.window.launch_button.isEnabled())
        self.assertEqual(self.window.status.property("severity"), "info")
        # Loading a populated scenario reveals both sets of saved settings.
        from navprobe.scenarios.library import ScenarioPreset
        self.window.static_section.set_expanded(False)
        self.window.dynamic_section.set_expanded(False)
        self.window.apply_preset(ScenarioPreset("Populated", "", scenario))
        self.assertFalse(self.window.object_panel.isHidden())
        self.assertFalse(self.window.dynamic_panel.isHidden())

    def test_optional_toml_load_button_populates_gui_without_running_or_exporting(self):
        """1.2.4.4/.5: clicking optional TOML import uses shared configuration."""
        config = self.root / "experiment.toml"
        config.write_text('''version = 1
[scenario]
corridor = [[8, 0]]
width = 3.0
dynamic_controller = "go-stop"
dynamic_go_min = 2.0
dynamic_go_max = 5.0
[run]
robot = "simple_robot"
simulation_speed = 2.0
[output]
xml = "must-not-be-created.xml"
''', encoding="utf-8")
        # The OS file chooser is replaced; its connected button/loader is real.
        with patch("navprobe.ui.editor.QFileDialog.getOpenFileName",
                   return_value=(str(config), "TOML")), \
             patch.object(QMessageBox, "warning") as warning:
            self.click(self.window.load_config_button)
        warning.assert_not_called()
        self.assertEqual(self.window.preview.scenario.width, 3)
        self.assertEqual(self.window.preview.scenario.corridors[0].length, 8)
        self.assertEqual(self.window.dynamic_controller.currentData(), "go-stop")
        self.assertEqual(float(self.window.dynamic_fields["go_min"].text()), 2)
        self.assertEqual(float(self.window.dynamic_fields["go_max"].text()), 5)
        self.assertEqual(self.window.simulation_speed.value(), 2)
        self.assertFalse((self.root / "must-not-be-created.xml").exists())
        self.assertEqual(self.window.process.state(), QProcess.ProcessState.NotRunning)

    def test_uc02_click_launch_edit_restart_and_stop_real_worker(self):
        """1.1.2.4, 2.1.1.4: the editor stays usable during real worker runs."""
        records = []
        starts = QSignalSpy(self.window.process.started)
        finishes = QSignalSpy(self.window.process.finished)
        with self.headless_worker(received=records), \
             patch.object(QMessageBox, "warning") as warning:
            self.click(self.window.launch_button)
            self.wait_until(lambda: self.window._last_monitor_snapshot is not None,
                            "The worker did not publish live monitoring")
            self.assertEqual(starts.count(), 1)
            first_pid = self.window.process.processId()
            self.assertTrue(self.window.stop_button.isEnabled())
            first_time = self.window._last_monitor_snapshot.elapsed_time
            self.wait_until(lambda: self.window._last_monitor_snapshot.elapsed_time > first_time,
                            "Monitoring did not continue while the editor was open")
            self.write(self.window.width, "2")
            self.assertIn("Restart", self.window.launch_button.text())
            self.assertEqual(self.window.process.processId(), first_pid)
            self.assertTrue(self.window.stop_button.isEnabled())
            self.click(self.window.launch_button)
            self.wait_until(lambda: starts.count() == 2 and
                            self.window._last_monitor_snapshot is not None,
                            "Restart did not start a replacement worker")
            self.assertNotEqual(self.window.process.processId(), first_pid)
            self.assertEqual(len(records), 2)
            first = json.loads(records[0].read_text(encoding="utf-8"))
            second = json.loads(records[1].read_text(encoding="utf-8"))
            self.assertNotEqual(first["width"], second["width"])
            self.assertEqual(second["width"], 2)
            last = self.window._last_monitor_snapshot
            self.click(self.window.stop_button)
            self.assertEqual(self.window.process.state(), QProcess.ProcessState.NotRunning)
            self.assertEqual(finishes.count(), 2)
            self.assertFalse(self.window.stop_button.isEnabled())
            self.assertTrue(self.window.launch_button.isEnabled())
            self.assertIsNotNone(self.window._last_monitor_snapshot)
            self.assertGreaterEqual(self.window._last_monitor_snapshot.elapsed_time,
                                    last.elapsed_time)
            self.assertIn("collisions", self.window.telemetry.text())
            warning.assert_not_called()

    def test_uc03_normal_worker_exit_retains_final_live_results(self):
        """1.1.3.1, 1.2.3.5: actual worker stdout reaches the visible panel."""
        with self.headless_worker(outcome="close"), \
             patch.object(QMessageBox, "warning") as warning:
            self.click(self.window.launch_button)
            self.wait_until(lambda: self.window._last_monitor_snapshot is not None and
                            self.window.process.state() == QProcess.ProcessState.NotRunning,
                            "The finite headless worker did not complete")
            result = self.window._last_monitor_snapshot
            self.assertEqual(result.status, "closed")
            self.assertGreater(result.elapsed_time, 0)
            self.assertEqual(result.collision_count, 0)
            self.assertFalse(result.goal_reached)
            self.assertIsNone(result.time_to_goal)
            for text in ("closed", "collisions 0", "goal not reached", "alpha", "speed",
                         "acceleration", "m/s^2"):
                self.assertIn(text, self.window.telemetry.text())
            self.assertTrue(self.window.launch_button.isEnabled())
            self.assertFalse(self.window.stop_button.isEnabled())
            warning.assert_not_called()

    def test_uc03_worker_failure_reports_error_and_last_available_measurements(self):
        """1.2.4.2, 2.1.1.2: execution failure differs from robot outcomes."""
        with self.headless_worker(outcome="error"), \
             patch.object(QMessageBox, "warning") as warning:
            self.click(self.window.launch_button)
            self.wait_until(lambda: warning.called,
                            "A failed real subprocess did not report its error")
            self.assertEqual(self.window.process.state(), QProcess.ProcessState.NotRunning)
            self.assertFalse(self.window.stop_button.isEnabled())
            self.assertTrue(self.window.launch_button.isEnabled())
            message = warning.call_args.args[2]
            self.assertIn("exit code 1", message)
            self.assertIn("Last measurements", message)
            self.assertIn("deliberate workflow-test worker failure", message)
            self.assertIn("Simulation error", self.window.telemetry.text())
            self.assertEqual(self.window._last_monitor_snapshot.collision_count, 0)


if __name__ == "__main__":
    unittest.main()
