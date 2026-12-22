"""Qt scenario editor with selectable presets and a managed MuJoCo process."""

import json
import os
from pathlib import Path
import sys
import uuid

from PySide6.QtCore import QProcess, Qt, QSettings
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QFileDialog, QFormLayout, QFrame,
    QHBoxLayout, QHeaderView, QInputDialog, QLabel, QLineEdit, QMainWindow,
    QMessageBox, QPushButton, QTableWidget, QTableWidgetItem,
    QVBoxLayout, QWidget, QScrollArea,
)

from ..assets import EXAMPLES, controller_mode, example_for_path
from ..experiments import open_package
from ..scenarios.library import (BUNDLED_DIRECTORY, ScenarioPreset, discover_presets,
                      load_preset, save_preset, user_scenario_directory)
from .preview import TrackPreview
from .inputs import PageScrollComboBox, PageScrollDoubleSpinBox, PageScrollSpinBox
from .sections import CollapsibleSection, WrappedNote
from ..scenarios import Corridor, Scenario, LoopScenario, Terrain, CIRCUITS, DungeonScenario, MazeScenario


STYLE = """
QWidget { font-family: 'DejaVu Sans', sans-serif; font-size: 13px; color: #233b3b; }
QMainWindow { background: #f1f5f4; }
QFrame#card { background: white; border: 1px solid #dce6e2; border-radius: 12px; }
QFrame#parameterSection { background: white; border: 1px solid #cbd9d3; border-radius: 6px; }
QToolButton#sectionToggle { background: #edf4f0; border: none; border-radius: 6px;
    padding: 10px; font-weight: 600; color: #233b3b; text-align: left; }
QToolButton#sectionToggle:hover { background: #dcece4; }
QToolButton#sectionToggle:focus { border: 1px solid #21816b; }
QLabel#heading { font-size: 25px; font-weight: 600; }
QLabel#section { font-size: 15px; font-weight: 600; }
QLabel#muted { color: #617773; }
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox { background: #f9fbfa; border: 1px solid #cbd9d3;
    border-radius: 6px; padding: 7px; min-height: 18px; }
QLineEdit:focus, QComboBox:focus, QSpinBox:focus { border: 1px solid #21816b; }
QComboBox QAbstractItemView { background: white; selection-background-color: #dceee7; }
QPushButton { background: #edf4f0; border: 1px solid #cbd9d3; border-radius: 6px; padding: 9px 14px; }
QPushButton:hover { background: #dcece4; }
QPushButton#primary { background: #176b56; color: white; border: none; font-weight: 600; }
QPushButton#primary:hover { background: #125541; }
QPushButton:disabled { background: #e5eae7; color: #899990; }
QTableWidget { background: white; alternate-background-color: #f5f8f6; border: 1px solid #dce6e2;
    border-radius: 6px; gridline-color: #e8efeb; selection-background-color: #dceee7;
    selection-color: #233b3b; }
QHeaderView::section { background: #edf4f0; padding: 8px; border: none; font-weight: 600; }
QCheckBox { spacing: 8px; }
QCheckBox::indicator { width: 16px; height: 16px; border-radius: 3px; }
QCheckBox::indicator:unchecked { background: white; border: 2px solid #617773; }
QCheckBox::indicator:checked { background: #176b56; border: 2px solid #176b56; }
QCheckBox::indicator:unchecked:hover { border-color: #21816b; background: #edf4f0; }
QCheckBox::indicator:checked:hover { background: #125541; border-color: #125541; }
QCheckBox::indicator:disabled { background: #e5eae7; border: 2px solid #899990; }
QCheckBox::indicator:checked:disabled { background: #899990; }
QLabel#telemetry, QLabel#executionStatus { color: #ffffff; background: #26313b;
    border-radius: 6px; padding: 10px; }
QLabel#executionStatus { border: 2px solid transparent; }
QLabel#executionStatus[severity="error"] { color: #ffffff; background: #612c34;
    border: 2px solid #e58b95; }
QMessageBox { background: #26313b; }
QMessageBox QLabel { color: #ffffff; background: transparent; }
QMessageBox QTextEdit, QMessageBox QPlainTextEdit { background: #1d252d; color: #ffffff; }
QMessageBox QPushButton { background: #394957; color: #ffffff; border: 1px solid #718393; }
QMessageBox QPushButton:hover { background: #4b6072; }
"""


def card(title):
    frame = QFrame()
    frame.setObjectName("card")
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(18, 16, 18, 16)
    layout.setSpacing(12)
    heading = QLabel(title)
    heading.setObjectName("section")
    layout.addWidget(heading)
    return frame, layout


class ScenarioWindow(QMainWindow):
    def __init__(self, library_directory=None):
        super().__init__()
        self.library_directory = Path(library_directory) if library_directory else user_scenario_directory()
        self.loading = self.dirty = self.stopping = False
        self.current_preset_index = -1
        self.current_category = "corridors"
        self.catalog = []
        self.loop_shape = "circle"
        self.config_run_directory = None
        self.last_run_directory = None
        self.last_error_output = ""
        self.setWindowTitle("NavProbe · Scenario studio")
        self.resize(1120, 820)
        self.setMinimumSize(930, 700)
        self.setStyleSheet(STYLE)
        central = QWidget()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(central)
        self.setCentralWidget(scroll)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(24, 20, 24, 20)
        layout.setSpacing(16)
        title = QLabel("Scenario studio")
        title.setObjectName("heading")
        layout.addWidget(title)
        subtitle = QLabel("Choose a robot, shape a track, and run your experiment.")
        subtitle.setObjectName("muted")
        layout.addWidget(subtitle)
        self.load_config_button = QPushButton("Load TOML configuration… (optional)")
        self.load_config_button.setToolTip("Load scenario and execution settings; normal widget editing needs no configuration file. Output paths in TOML do not trigger exports.")
        self.load_config_button.clicked.connect(self.import_config)
        layout.addWidget(self.load_config_button)
        self.source_choice = PageScrollComboBox()
        self.source_choice.addItem("Built-in experiments / generated tracks", "generated")
        self.source_choice.addItem("Import MuJoCo scene XML", "scene")
        self.source_choice.addItem("Full ZIP testing", "full")
        self.source_choice.addItem("Robot + controller ZIP on generated track", "robot")
        layout.addWidget(self.source_choice)
        self.scene_card, scene_layout = card("MuJoCo scene")
        layout.addWidget(self.scene_card)
        scene_row = QHBoxLayout()
        self.scene_path = QLineEdit()
        self.scene_path.setPlaceholderText("Select a complete scene.xml file")
        scene_row.addWidget(self.scene_path)
        scene_browse = QPushButton("Browse…")
        scene_browse.clicked.connect(self.browse_scene)
        scene_row.addWidget(scene_browse)
        scene_layout.addLayout(scene_row)
        scene_note = QLabel("Loads the complete scene, including any robots already in it. Keep its referenced assets "
                            "and includes in place. No additional robot or generated track is added. "
                            "Automatic line following is unavailable; use the viewer's actuator controls where provided. Generated cylinders stay at their initial poses in XML; load a scenario JSON/TOML to execute bounce motion.")
        scene_note.setWordWrap(True)
        scene_layout.addWidget(scene_note)
        self.scene_card.hide()
        self.package_card, package_layout = card("Experiment package")
        layout.addWidget(self.package_card)
        package_row = QHBoxLayout()
        self.package_path = QLineEdit()
        self.package_path.setPlaceholderText("Any ZIP containing python/main.py and scenes/, or experiment.json")
        package_row.addWidget(self.package_path)
        package_browse = QPushButton("Browse ZIP…")
        package_browse.clicked.connect(self.browse_package)
        package_row.addWidget(package_browse)
        package_layout.addLayout(package_row)
        dependency_row = QHBoxLayout()
        dependency_row.addWidget(QLabel("Menagerie (optional)"))
        self.menagerie_path = QLineEdit(str(QSettings("line-tracker-sim", "studio").value("menagerie", "")))
        dependency_row.addWidget(self.menagerie_path)
        dependency_browse = QPushButton("Choose folder…")
        dependency_browse.clicked.connect(self.browse_menagerie)
        dependency_row.addWidget(dependency_browse)
        package_layout.addLayout(dependency_row)
        package_note = QLabel("Full ZIP testing uses your environment, robot, and controller. Without a manifest, python/main.py runs directly. "
                              "Advanced packages can use experiment.json. "
                              "You will be asked to trust the Python code before it runs. "
                              "A full experiment supplies its own environment; robot packages use the track below.")
        package_note.setWordWrap(True)
        package_layout.addWidget(package_note)
        self.package_card.hide()
        columns = QHBoxLayout()
        columns.setSpacing(18)
        layout.addLayout(columns, 1)
        left, right = QVBoxLayout(), QVBoxLayout()
        columns.addLayout(left, 5)
        columns.addLayout(right, 6)

        robot_card, robot_layout = card("Robot")
        self.robot_card = robot_card
        left.addWidget(robot_card)
        self.robot_choice = PageScrollComboBox()
        for example in EXAMPLES:
            self.robot_choice.addItem(example.label, str(example.path))
        self.robot_choice.addItem("Custom MJCF model…", None)
        robot_layout.addWidget(self.robot_choice)
        robot_row = QHBoxLayout()
        self.robot_path = QLineEdit(str(EXAMPLES[0].path))
        self.robot_path.setAccessibleName("Robot XML path")
        self.robot_path.setToolTip("Keep referenced meshes and textures in their original folders.")
        robot_row.addWidget(self.robot_path)
        browse = QPushButton("Browse…")
        browse.clicked.connect(self.browse_robot)
        robot_row.addWidget(browse)
        robot_layout.addLayout(robot_row)
        self.auto_follow = QCheckBox("Automatically follow the line")
        self.auto_follow.setChecked(True)
        self.auto_follow.setText("Automatically drive robot")
        self.auto_follow.setToolTip("Use the controller bundled with the selected robot; navigation is selected automatically for the scenario.")
        robot_layout.addWidget(self.auto_follow)
        navigation_form = QFormLayout()
        self.grid_resolution = PageScrollDoubleSpinBox()
        self.grid_resolution.setRange(.05, 2)
        self.grid_resolution.setSingleStep(.05)
        self.grid_resolution.setValue(.25)
        self.grid_resolution.setSuffix(" m")
        self.navigation_clearance = PageScrollDoubleSpinBox()
        self.navigation_clearance.setRange(0, 2)
        self.navigation_clearance.setSingleStep(.05)
        self.navigation_clearance.setSpecialValueText("Auto (at least 0.3 m)")
        self.navigation_clearance.setValue(0)
        self.simulation_speed = PageScrollDoubleSpinBox()
        self.simulation_speed.setRange(.1, 20)
        self.simulation_speed.setSingleStep(1)
        self.simulation_speed.setValue(1)
        self.simulation_speed.setSuffix(" ×")
        self.simulation_speed.setToolTip("Requested playback rate; limited by physics/controller cost. Restart the simulation to apply a changed value.")
        self.simulation_speed.valueChanged.connect(self._playback_changed)
        navigation_form.addRow("A* grid spacing", self.grid_resolution)
        navigation_form.addRow("Navigation clearance", self.navigation_clearance)
        navigation_form.addRow("Simulation playback", self.simulation_speed)
        robot_layout.addLayout(navigation_form)
        self.robot_note = QLabel("Ideal geometric tracking · bundled robot controller")
        self.robot_note.setObjectName("muted")
        self.robot_note.setWordWrap(True)
        robot_layout.addWidget(self.robot_note)

        scenario_card, scenario_layout = card("Scenario")
        self.scenario_card = scenario_card
        left.addWidget(scenario_card, 1)
        self.category_choice = PageScrollComboBox()
        self.category_choice.addItem("Corridor tracks", "corridors")
        self.category_choice.addItem("Loop tracks", "loops")
        self.category_choice.addItem("BSP dungeons", "dungeons")
        self.category_choice.addItem("Grid mazes", "mazes")
        scenario_layout.addWidget(self.category_choice)
        self.preset_choice = PageScrollComboBox()
        scenario_layout.addWidget(self.preset_choice)
        self.description = QLabel()
        self.description.setObjectName("muted")
        self.description.setWordWrap(True)
        scenario_layout.addWidget(self.description)
        library_buttons = QHBoxLayout()
        import_button = QPushButton("Import JSON…")
        import_button.clicked.connect(self.import_scenario)
        self.save_button = QPushButton("Save to library…")
        self.save_button.clicked.connect(self.save_scenario)
        library_buttons.addWidget(import_button)
        library_buttons.addWidget(self.save_button)
        scenario_layout.addLayout(library_buttons)
        self.scenic_button = QPushButton("Sample Scenic flat corridors…")
        self.scenic_button.setToolTip("Sample 2–8 connected corridors, a shared width, and relative turns on flat ground. Requires the scenic extra.")
        self.scenic_button.clicked.connect(self.sample_scenic_scenario)
        scenario_layout.addWidget(self.scenic_button)
        form = self.parameters_form = QFormLayout()
        self.count = PageScrollSpinBox()
        self.count.setRange(1, 100)
        self.width = QLineEdit("0.8")
        self.line_width = QLineEdit("0.025")
        self.radius = QLineEdit("2.0")
        form.addRow("Corridors", self.count)
        form.addRow("Radius / scale (m)", self.radius)
        form.addRow("Track width (m)", self.width)
        form.addRow("Line width (m)", self.line_width)
        scenario_layout.addLayout(form)
        self.dungeon_panel = QFrame()
        dungeon_form = QFormLayout(self.dungeon_panel)
        self.dungeon_fields = {}
        for key, label, default in (
            ("map_width", "Ground width (m)", "200"),
            ("map_height", "Ground height (m)", "200"),
            ("room_count", "Rooms (2–64)", "6"),
            ("room_min", "Min. side / diameter (m)", "8"),
            ("room_max", "Max. side / diameter (m)", "16"),
            ("layout_seed", "Layout seed", "42"),
        ):
            field = QLineEdit(default)
            field.textChanged.connect(self._edited)
            self.dungeon_fields[key] = field
            dungeon_form.addRow(label, field)
        self.dungeon_shape = PageScrollComboBox()
        self.dungeon_shape.addItem("Rectangular", "rectangular")
        self.dungeon_shape.addItem("Circular", "circular")
        self.dungeon_shape.currentIndexChanged.connect(self._edited)
        dungeon_form.addRow("Room shape", self.dungeon_shape)
        dungeon_note = QLabel("Flat ground only. Width above controls passages. The line is a known start-to-goal route; it does not solve or explore the dungeon.")
        dungeon_note.setWordWrap(True)
        dungeon_form.addRow(dungeon_note)
        scenario_layout.addWidget(self.dungeon_panel)
        self.object_panel = QFrame()
        object_layout = QVBoxLayout(self.object_panel)
        object_form = QFormLayout()
        object_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        object_layout.addLayout(object_form)
        self.object_fields = {}
        for key, label, default in (
            ("count", "Static boxes (0–30)", "0"),
            ("seed", "Object seed (Scenic)", "42"),
            ("min_size", "Min. box side (m)", "0.25"),
            ("max_size", "Max. box side (m)", "0.6"),
            ("height", "Box height (m)", "0.4"),
            ("clearance", "Wall / box clearance (m)", "0.1"),
            ("robot_radius", "Manual footprint radius (m)", "0.3"),
        ):
            field = QLineEdit(default)
            field.editingFinished.connect(self._edited)
            self.object_fields[key] = field
            object_form.addRow(label, field)
        self.automatic_footprint = QCheckBox("Infer from selected robot collision geometry")
        self.automatic_footprint.setChecked(True)
        self.object_fields["robot_radius"].setEnabled(False)
        self.footprint_margin = PageScrollDoubleSpinBox()
        self.footprint_margin.setRange(0, 100)
        self.footprint_margin.setDecimals(3)
        self.footprint_margin.setValue(.05)
        self.footprint_margin.setSuffix(" m")
        self.footprint_body = QLineEdit()
        self.footprint_body.setPlaceholderText("Automatic single robot tree")
        self.footprint_body.setToolTip("Select the root body when the XML contains several robot trees.")
        self.footprint_note = WrappedNote()
        object_form.addRow(self.automatic_footprint)
        object_form.addRow("Inference clearance margin", self.footprint_margin)
        object_form.addRow("Robot root body (optional)", self.footprint_body)
        object_form.addRow(self.footprint_note)
        self.automatic_footprint.toggled.connect(self._footprint_mode_changed)
        self.footprint_margin.valueChanged.connect(self._edited)
        self.footprint_body.editingFinished.connect(self._edited)
        self.object_placement = PageScrollComboBox()
        self.object_placement.addItem("Navigation challenge (route may be blocked)", "navigation")
        self.object_placement.addItem("Keep baseline route clear", "clear-route")
        self.object_placement.currentIndexChanged.connect(self._edited)
        object_form.addRow("Object placement", self.object_placement)
        self.object_note = WrappedNote("Static boxes use Scenic on every layout. Navigation mode targets the route while preserving access to mission anchors; clear-route protects the baseline. Enlarge narrow tracks if boxes cannot fit. Flat populated tracks use A* with the simple robot or sensor DWA with TIAGo; line following does not avoid boxes. Finish editing to update; 0 disables objects.")
        object_layout.addWidget(self.object_note)
        self.static_section = CollapsibleSection("Static obstacles", self.object_panel)
        scenario_layout.addWidget(self.static_section)
        self.dynamic_panel = QFrame()
        dynamic_layout = QVBoxLayout(self.dynamic_panel)
        dynamic_form = QFormLayout()
        dynamic_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        dynamic_layout.addLayout(dynamic_form)
        self.dynamic_controller = PageScrollComboBox()
        self.dynamic_controller.addItem("Bounce with bounded variation", "bounce")
        self.dynamic_controller.addItem("Go and stop randomly (green)", "go-stop")
        self.dynamic_controller.addItem("Random mix (50% bounce / 50% go-stop)", "mixed")
        self.dynamic_controller.currentIndexChanged.connect(self._edited)
        dynamic_form.addRow("Movement type", self.dynamic_controller)
        self.dynamic_fields = {}
        for key, label, default in (
            ("count", "Moving cylinders (0–30)", "0"),
            ("seed", "Dynamic placement seed", "42"),
            ("motion_seed", "Motion seed", "42"),
            ("go_min", "Go min duration (simulation s)", "1"),
            ("go_max", "Go max duration (simulation s)", "4"),
            ("stop_min", "Stop min duration (simulation s)", "0.5"),
            ("stop_max", "Stop max duration (simulation s)", "2"),
            ("radius", "Cylinder radius (m)", "0.25"),
            ("height", "Cylinder height (m)", "0.5"),
            ("clearance", "Dynamic clearance (m)", "0.1"),
            ("speed", "Initial speed (m/s)", "0.35"),
            ("min_speed", "Minimum speed (m/s)", "0.1"),
            ("max_speed", "Maximum speed (m/s)", "0.8"),
            ("angle_jitter", "Bounce angle variation (%)", "10"),
            ("speed_jitter", "Bounce speed variation (%)", "10"),
        ):
            field = QLineEdit(default)
            field.editingFinished.connect(self._edited)
            self.dynamic_fields[key] = field
            dynamic_form.addRow(label, field)
        self.dynamic_note = WrappedNote("Flat layouts only. Go-stop cylinders are green; each move/pause duration is sampled at runtime within its min/max bounds (simulation seconds). Scenic samples initial positions/headings after static boxes. Cylinders bounce off boundaries/boxes and other cylinders. Robot impacts use actual contact, without a protective buffer, and count regardless of fault; motion is prescribed. Variation is relative to incoming speed/reflected incidence angle. Exported XML shows initial positions; run a scenario for motion. The controller receives current agent positions, not their policies. Set Moving cylinders to 0 to disable them.")
        dynamic_layout.addWidget(self.dynamic_note)
        self.dynamic_section = CollapsibleSection("Dynamic obstacles", self.dynamic_panel)
        scenario_layout.addWidget(self.dynamic_section)
        self.maze_panel = QFrame()
        maze_form = QFormLayout(self.maze_panel)
        self.maze_algorithm = PageScrollComboBox()
        from ..scenarios.maze import ALGORITHMS
        for key, label in ALGORITHMS.items():
            self.maze_algorithm.addItem(label, key)
        maze_form.addRow("Maze algorithm", self.maze_algorithm)
        self.maze_fields = {}
        for key, label, default in (
            ("rows", "Rows (2–40)", "8"),
            ("columns", "Columns (2–40)", "8"),
            ("cell_size", "Cell-centre spacing (m)", "3"),
            ("layout_seed", "Layout seed", "42"),
            ("newest_probability", "Newest-cell probability (0–1)", "0.5"),
            ("loop_fraction", "Extra-connection fraction (0–1)", "0"),
        ):
            field = QLineEdit(default)
            field.editingFinished.connect(self._edited)
            self.maze_fields[key] = field
            maze_form.addRow(label, field)
        self.maze_algorithm.currentIndexChanged.connect(self._maze_algorithm_changed)
        maze_note = QLabel("Flat ground. Track width controls usable passages; cell spacing must exceed it by at least 0.1 m. Zero extra connections gives a perfect maze. Newest probability affects Growing Tree only: 1 matches DFS, 0 selects random active cells. Start is cell (0,0); goal is a farthest cell by graph distance.")
        maze_note.setWordWrap(True)
        maze_form.addRow(maze_note)
        scenario_layout.addWidget(self.maze_panel)
        self.table = QTableWidget(0, 2)
        self.table.setHorizontalHeaderLabels(["Length (m)", "Turn (°)"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.verticalHeader().setDefaultSectionSize(26)
        self.table.setAlternatingRowColors(True)
        self.table.setMinimumHeight(150)
        scenario_layout.addWidget(self.table, 1)
        angles = self.angles = QLabel("Relative turns: + left, − right. First corridor faces +X.")
        angles.setWordWrap(True)
        angles.setObjectName("muted")
        scenario_layout.addWidget(angles)
        self.loop_note = QLabel("Closed circuit: automatic driving repeats laps until stopped.\n\n"
                                "The figure-eight has a flat crossing shared by both lobes.")
        self.loop_note.setWordWrap(True)
        self.loop_note.setObjectName("muted")
        scenario_layout.addWidget(self.loop_note)

        preview_card, preview_layout = card("Track preview")
        self.preview_card = preview_card
        right.addWidget(preview_card, 1)
        self.preview = TrackPreview()
        preview_layout.addWidget(self.preview, 1)
        self.summary = QLabel()
        self.summary.setObjectName("section")
        preview_layout.addWidget(self.summary)
        note = QLabel("Top view · schematic preview. MuJoCo opens in a separate window.")
        note.setObjectName("muted")
        note.setWordWrap(True)
        preview_layout.addWidget(note)
        terrain_card, terrain_layout = card("Ground surface")
        self.terrain_card = terrain_card
        right.addWidget(terrain_card)
        terrain_form = QFormLayout()
        terrain_layout.addLayout(terrain_form)
        self.terrain_mode = PageScrollComboBox()
        for label, mode in (("Flat", "flat"), ("Smooth waves", "waves"), ("Random bumps", "random")):
            self.terrain_mode.addItem(label, mode)
        self.terrain_height = PageScrollDoubleSpinBox()
        self.terrain_height.setRange(0, 30)
        self.terrain_height.setSuffix(" cm")
        self.terrain_height.setSingleStep(0.5)
        self.terrain_spacing = PageScrollDoubleSpinBox()
        self.terrain_spacing.setRange(0.1, 10)
        self.terrain_spacing.setSuffix(" m")
        self.terrain_spacing.setSingleStep(0.1)
        self.terrain_resolution = PageScrollSpinBox()
        self.terrain_resolution.setRange(33, 513)
        self.terrain_seed = PageScrollSpinBox()
        self.terrain_seed.setRange(0, 2147483647)
        for label, widget in (("Surface", self.terrain_mode), ("Height variation", self.terrain_height),
                              ("Bump spacing", self.terrain_spacing), ("Grid resolution", self.terrain_resolution),
                              ("Random seed", self.terrain_seed)):
            terrain_form.addRow(label, widget)
        terrain_note = QLabel("0.3 cm is only 3 mm and looks almost flat. Try 5–10 cm to inspect the shape with automatic driving off. The start area stays level. Click Restart to apply changes.")
        terrain_note.setWordWrap(True)
        terrain_note.setObjectName("muted")
        terrain_layout.addWidget(terrain_note)
        self.terrain_mode.currentIndexChanged.connect(self._terrain_changed)
        for widget in (self.terrain_height, self.terrain_spacing, self.terrain_resolution, self.terrain_seed):
            widget.valueChanged.connect(self._edited)
        self.telemetry = QLabel("Live monitoring: waiting for simulation")
        self.telemetry.setObjectName("telemetry")
        self.telemetry.setTextFormat(Qt.TextFormat.PlainText)
        self.telemetry.setWordWrap(True)
        right.addWidget(self.telemetry)
        self._monitor_buffer=""
        self._last_monitor_snapshot=None
        self.status = WrappedNote("Ready")
        self.status.setObjectName("executionStatus")
        self.status.setProperty("severity", "info")
        right.addWidget(self.status)
        self.launch_button = QPushButton("Open MuJoCo simulation")
        self.launch_button.setObjectName("primary")
        self.launch_button.clicked.connect(self.launch)
        right.addWidget(self.launch_button)
        self.stop_button = QPushButton("Stop simulation")
        self.stop_button.setEnabled(False)
        self.stop_button.clicked.connect(self.stop_simulation)
        right.addWidget(self.stop_button)

        self.process = QProcess(self)
        self.process.started.connect(self._send_scenario)
        self.process.readyReadStandardError.connect(self._read_errors)
        self.process.readyReadStandardOutput.connect(self._read_monitoring)
        self.process.finished.connect(self._simulation_finished)
        self.process.errorOccurred.connect(self._process_error)
        self.robot_choice.currentIndexChanged.connect(self._robot_selected)
        self.robot_path.textChanged.connect(self._robot_changed)
        self.auto_follow.toggled.connect(lambda _checked: self._update_navigation_controls(self.preview.scenario))
        self.preset_choice.currentIndexChanged.connect(self._preset_selected)
        self.category_choice.currentIndexChanged.connect(self._category_selected)
        self.count.valueChanged.connect(self._resize_corridors)
        self.table.itemChanged.connect(self._edited)
        self.width.textChanged.connect(self._edited)
        self.line_width.textChanged.connect(self._edited)
        self.radius.textChanged.connect(self._edited)
        self.source_choice.currentIndexChanged.connect(self._source_changed)
        self.scene_path.textChanged.connect(self.refresh)
        self.package_path.textChanged.connect(self.refresh)
        errors = []
        self.loading = True
        for directory, label in ((BUNDLED_DIRECTORY, "Built-in"), (self.library_directory, "Saved")):
            entries, failures = discover_presets(directory)
            errors.extend(failures)
            for _, preset in entries:
                self.catalog.append((preset, label))
        self.loading = False
        self._fill_presets("corridors")
        if errors:
            self._set_status("Some scenario files could not be loaded. Hover for details.", error=True)
            self.status.setToolTip("\n".join(errors))

    def browse_scene(self):
        path, _ = QFileDialog.getOpenFileName(self, "Select MuJoCo scene", "", "MuJoCo XML (*.xml)")
        if path:
            self.scene_path.setText(path)

    def browse_package(self):
        path, _ = QFileDialog.getOpenFileName(self, "Select experiment package", "", "Experiment ZIP (*.zip)")
        if path:
            self.package_path.setText(path)

    def browse_menagerie(self):
        path = QFileDialog.getExistingDirectory(self, "Select mujoco_menagerie directory", self.menagerie_path.text())
        if path:
            self.menagerie_path.setText(path)
            QSettings("line-tracker-sim", "studio").setValue("menagerie", path)

    def _source_changed(self, *_):
        source = self.source_choice.currentData()
        self.scene_card.setVisible(source == "scene")
        self.package_card.setVisible(source in ("full", "robot"))
        self.robot_card.setVisible(source == "generated")
        for widget in (self.scenario_card, self.preview_card, self.terrain_card):
            widget.setVisible(source in ("generated", "robot"))
        self.refresh()

    def _robot_selected(self, index):
        path = self.robot_choice.itemData(index)
        if path:
            self.robot_path.setText(path)
        else:
            self.browse_robot()
            self._robot_changed()

    def browse_robot(self):
        path, _ = QFileDialog.getOpenFileName(self, "Select robot model", "", "MuJoCo XML (*.xml)")
        if path:
            self.robot_path.setText(path)

    def _robot_changed(self, *_):
        example = example_for_path(self.robot_path.text())
        self.robot_choice.blockSignals(True)
        self.robot_choice.setCurrentIndex(EXAMPLES.index(example) if example else len(EXAMPLES))
        self.robot_choice.blockSignals(False)
        self.auto_follow.setEnabled(example is not None)
        self.auto_follow.setChecked(example is not None)
        self.robot_note.setText("Known-map A* + laser/sonar DWA · flat ground · use 2 m passages or wider" if example and example.key in ("tiago_robot", "tiago_predictive_robot") else
                                "Ideal geometric tracking · bundled robot controller" if example else
                                "Custom model · manual controls. Start at the origin, facing +X, on z=0.")
        self.refresh()

    def _update_navigation_controls(self, scenario):
        planning = False
        if scenario is not None and self.auto_follow.isChecked():
            try:
                planning = controller_mode(self.robot_path.text(), scenario) in ("astar", "dwa")
            except ValueError:
                pass  # Run preparation reports unsupported robot/terrain combinations.
        self.grid_resolution.setEnabled(planning)
        self.navigation_clearance.setEnabled(planning)
        return planning

    def _discard_edits(self):
        return not self.dirty or QMessageBox.question(
            self, "Unsaved scenario", "Discard unsaved scenario edits?",
            QMessageBox.StandardButton.Discard | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel) == QMessageBox.StandardButton.Discard

    def _category_selected(self, index):
        if self.loading:
            return
        if not self._discard_edits():
            self.category_choice.blockSignals(True)
            self.category_choice.setCurrentIndex(self.category_choice.findData(self.current_category))
            self.category_choice.blockSignals(False)
            return
        self._fill_presets(self.category_choice.itemData(index))

    def _fill_presets(self, category, selected=None):
        self.loading = True
        self.current_category = category
        self.category_choice.setCurrentIndex(self.category_choice.findData(category))
        self.preset_choice.clear()
        selected_index = 0
        for preset, label in self.catalog:
            if ("mazes" if isinstance(preset.scenario, MazeScenario) else "dungeons" if isinstance(preset.scenario, DungeonScenario) else "loops" if preset.scenario.closed else "corridors") == category:
                self.preset_choice.addItem(f"{preset.name} · {label}", preset)
                if preset is selected:
                    selected_index = self.preset_choice.count() - 1
        self.preset_choice.setCurrentIndex(selected_index)
        self.current_preset_index = self.preset_choice.currentIndex()
        self.loading = False
        if self.current_preset_index >= 0:
            self.apply_preset(self.preset_choice.currentData())
        else:
            scenario = MazeScenario() if category == "mazes" else DungeonScenario() if category == "dungeons" else LoopScenario() if category == "loops" else Scenario((Corridor(2),))
            self.apply_preset(ScenarioPreset("Custom track", "", scenario))

    def _preset_selected(self, index):
        if self.loading or index < 0:
            return
        if not self._discard_edits():
            self.preset_choice.blockSignals(True)
            self.preset_choice.setCurrentIndex(self.current_preset_index)
            self.preset_choice.blockSignals(False)
            return
        self.current_preset_index = index
        self.apply_preset(self.preset_choice.itemData(index))

    def apply_preset(self, preset):
        self.loading = True
        self.description.setText(preset.description)
        terrain = preset.scenario.terrain
        self.terrain_mode.setCurrentIndex(self.terrain_mode.findData(terrain.mode))
        self.terrain_height.setValue(terrain.height * 100)
        self.terrain_spacing.setValue(terrain.spacing)
        self.terrain_resolution.setValue(terrain.resolution)
        self.terrain_seed.setValue(terrain.seed)
        self._terrain_changed()
        maze = isinstance(preset.scenario, MazeScenario)
        dungeon = isinstance(preset.scenario, DungeonScenario)
        self.maze_panel.setVisible(maze)
        self.dungeon_panel.setVisible(dungeon)
        self.terrain_card.setEnabled(not (dungeon or maze))
        closed = preset.scenario.closed
        self.parameters_form.setRowVisible(self.count, not closed and not dungeon and not maze)
        self.parameters_form.setRowVisible(self.radius, closed)
        self.table.setVisible(not closed and not dungeon and not maze)
        self.angles.setVisible(not closed and not dungeon and not maze)
        self.loop_note.setVisible(closed)
        self._loaded_scenario = preset.scenario
        self.static_section.set_expanded(preset.scenario.objects.count > 0)
        self.dynamic_section.set_expanded(preset.scenario.dynamics.count > 0)
        self.object_placement.setCurrentIndex(self.object_placement.findData(preset.scenario.objects.placement))
        for key, field in self.object_fields.items():
            field.setText(str(getattr(preset.scenario.objects, key)))
        self.dynamic_controller.setCurrentIndex(self.dynamic_controller.findData(preset.scenario.dynamics.controller))
        for key, field in self.dynamic_fields.items():
            value = getattr(preset.scenario.dynamics,key)
            field.setText(str(value*100 if key.endswith('jitter') else value))
        self.width.setText(str(preset.scenario.width))
        self.line_width.setText(str(preset.scenario.line_width))
        if maze:
            for key, field in self.maze_fields.items():
                field.setText(str(getattr(preset.scenario, key)))
            self.maze_algorithm.setCurrentIndex(self.maze_algorithm.findData(preset.scenario.algorithm))
            self.maze_fields["newest_probability"].setEnabled(preset.scenario.algorithm == "growing-tree")
        elif dungeon:
            for key, field in self.dungeon_fields.items():
                field.setText(str(getattr(preset.scenario, key)))
            self.dungeon_shape.setCurrentIndex(self.dungeon_shape.findData(preset.scenario.room_shape))
        elif closed:
            self.loop_shape = preset.scenario.shape
            self.parameters_form.labelForField(self.radius).setText(
                CIRCUITS[self.loop_shape].size_label)
            self.radius.setText(str(preset.scenario.radius))
        else:
            self.count.setValue(len(preset.scenario.corridors))
            self.table.setRowCount(len(preset.scenario.corridors))
            for index, part in enumerate(preset.scenario.corridors):
                self._set_row(index, part.length, part.turn)
        self.loading = False
        self.dirty = False
        self.refresh()

    def _set_row(self, row, length, turn):
        self.table.setItem(row, 0, QTableWidgetItem(str(length)))
        item = QTableWidgetItem(str(turn) if row else "0")
        if row == 0:
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
        self.table.setItem(row, 1, item)

    def _resize_corridors(self, count):
        if self.loading:
            return
        self.loading = True
        previous = self.table.rowCount()
        self.table.setRowCount(count)
        for row in range(previous, count):
            self._set_row(row, 2.0, 0.0)
        self.loading = False
        self._edited()

    def _maze_algorithm_changed(self, *_):
        self.maze_fields["newest_probability"].setEnabled(self.maze_algorithm.currentData() == "growing-tree")
        self._edited()

    def _terrain_changed(self, *_):
        mode = self.terrain_mode.currentData()
        for widget in (self.terrain_height, self.terrain_spacing, self.terrain_resolution):
            widget.setEnabled(mode != "flat")
        self.terrain_seed.setEnabled(mode == "random")
        self._edited()

    def _footprint_mode_changed(self, automatic):
        self.object_fields["robot_radius"].setEnabled(not automatic)
        self.footprint_margin.setEnabled(automatic)
        self.footprint_body.setEnabled(automatic)
        self._edited()

    def scenario(self, *, robot_path=None):
        from dataclasses import replace
        from ..services import ScenarioOptions, configure_scenario
        base = self._base_scenario()
        loaded = getattr(self, "_loaded_scenario", None)
        if loaded is not None and replace(loaded, objects=base.objects, static_objects=None, dynamics=base.dynamics, dynamic_objects=None) == base:
            base = loaded
        try:
            values = {key: int(field.text()) if key in ("count", "seed") else float(field.text())
                      for key, field in self.object_fields.items()}
        except ValueError as exc:
            raise ValueError(f"Invalid static object settings: {exc}") from exc
        try:
            dynamic = {key: int(field.text()) if key in ('count','seed','motion_seed') else float(field.text())
                       for key,field in self.dynamic_fields.items()}
        except ValueError as exc:
            raise ValueError(f"Invalid dynamic obstacle settings: {exc}") from exc
        automatic = self.automatic_footprint.isChecked()
        options = ScenarioOptions(scenario=base,
            dynamic_objects=dynamic['count'], dynamic_seed=dynamic['seed'],motion_seed=dynamic['motion_seed'],
            dynamic_controller=self.dynamic_controller.currentData(),
            dynamic_go_min=dynamic['go_min'], dynamic_go_max=dynamic['go_max'], dynamic_stop_min=dynamic['stop_min'], dynamic_stop_max=dynamic['stop_max'],
            dynamic_radius=dynamic['radius'],
            dynamic_height=dynamic['height'],dynamic_clearance=dynamic['clearance'],dynamic_speed=dynamic['speed'],
            dynamic_min_speed=dynamic['min_speed'],dynamic_max_speed=dynamic['max_speed'],
            bounce_angle_jitter=dynamic['angle_jitter']/100,bounce_speed_jitter=dynamic['speed_jitter']/100,
            static_objects=values["count"], object_seed=values["seed"],
            object_min_size=values["min_size"], object_max_size=values["max_size"],
            object_height=values["height"], object_clearance=values["clearance"],
            object_placement=self.object_placement.currentData(),
            robot_radius=None if automatic else values["robot_radius"],
            footprint_margin=self.footprint_margin.value() if automatic else None,
            robot_body=(self.footprint_body.text().strip() or None) if automatic else None)
        self.footprint_note.clear()
        if self.source_choice.currentData() == "robot" and robot_path is None and automatic:
            with open_package(self.package_path.text(), menagerie_directory=self.menagerie_path.text() or None) as experiment:
                if experiment.mode != "robot":
                    raise ValueError("Choose a robot-only ZIP for generated environments.")
                result = configure_scenario(options, robot_path=experiment.model_path)
        else:
            result = configure_scenario(options, robot_path=robot_path or self.robot_path.text())
        inferred = result.footprint
        source = f"Inferred from {inferred.body}: raw {inferred.raw_radius:.3f} m + margin {inferred.margin:g} m" if inferred else "Manual footprint"
        self.footprint_note.setText(f"{source}. Effective radius: {result.scenario.objects.robot_radius:.3f} m. Initial-pose planar check only.")
        return result.scenario

    def _base_scenario(self):
        terrain = Terrain(self.terrain_mode.currentData(), self.terrain_height.value()/100,
                          self.terrain_spacing.value(), self.terrain_resolution.value(), self.terrain_seed.value())
        if self.current_category == "mazes":
            try:
                values = {key: int(field.text()) if key in ("rows", "columns", "layout_seed") else float(field.text())
                          for key, field in self.maze_fields.items()}
                return MazeScenario(**values, algorithm=self.maze_algorithm.currentData(),
                                    width=float(self.width.text()), line_width=float(self.line_width.text()), terrain=terrain)
            except ValueError as exc:
                raise ValueError(f"Invalid maze settings: {exc}") from exc
        if self.current_category == "dungeons":
            try:
                values = {key: (int(field.text()) if key in ("room_count", "layout_seed") else float(field.text()))
                          for key, field in self.dungeon_fields.items()}
            except ValueError as exc:
                raise ValueError("Enter valid dungeon dimensions, integer room count, and integer layout seed.") from exc
            return DungeonScenario(**values, room_shape=self.dungeon_shape.currentData(),
                                   width=float(self.width.text()), line_width=float(self.line_width.text()), terrain=terrain)
        if self.current_category == "loops":
            return LoopScenario(self.loop_shape, float(self.radius.text()),
                                float(self.width.text()), float(self.line_width.text()), terrain)
        return Scenario(tuple(Corridor(float(self.table.item(row, 0).text()),
                                        float(self.table.item(row, 1).text()))
                              for row in range(self.table.rowCount())),
                        float(self.width.text()), float(self.line_width.text()), terrain)

    def _playback_changed(self, *_):
        if hasattr(self,"process") and self.process.state() != QProcess.ProcessState.NotRunning:
            self._set_status("Playback speed changed. Restart the simulation to apply it; achieved speed depends on computation time.")

    def _set_status(self, message, *, error=False):
        severity = "error" if error else "info"
        if self.status.property("severity") != severity:
            self.status.setProperty("severity", severity)
            self.status.style().unpolish(self.status)
            self.status.style().polish(self.status)
            self.status.update()
        self.status.setText(f"Error: {message}" if error else message)

    def _edited(self, *_):
        if not self.loading:
            self.dirty = True
            self.refresh()

    def refresh(self):
        for section, field, singular, plural in ((self.static_section, self.object_fields["count"], "box", "boxes"),
                                                 (self.dynamic_section, self.dynamic_fields["count"], "moving cylinder", "moving cylinders")):
            try:
                count = int(field.text())
                summary = f"{count} {singular if count == 1 else plural}" if 0 <= count <= 30 else "Check count"
            except ValueError:
                summary = "Check count"
            section.set_summary(summary)
        source = self.source_choice.currentData()
        if source in ("full", "robot"):
            valid = bool(self.package_path.text().strip()) and Path(self.package_path.text()).expanduser().is_file()
            error = "Select an experiment ZIP."
            if source == "robot":
                try:
                    selected = self.scenario()
                    self.preview.set_scenario(selected)
                    self.summary.setText(f"{'Closed loop' if selected.closed else 'Corridor track'} · {selected.total_length:.1f} m")
                except (ValueError, OSError) as exc:
                    valid, error = False, str(exc)
                    self.preview.set_scenario(None)
            running = self.process.state() != QProcess.ProcessState.NotRunning
            self.launch_button.setEnabled(valid)
            self.launch_button.setText("Restart experiment" if running else "Open experiment")
            self._set_status("Package will be validated before approval and launch." if valid else error, error=not valid)
            self.save_button.setEnabled(source == "robot" and self.preview.scenario is not None)
            return
        if self.source_choice.currentData() == "scene":
            running = self.process.state() != QProcess.ProcessState.NotRunning
            valid = bool(self.scene_path.text().strip()) and Path(self.scene_path.text()).expanduser().is_file()
            self.launch_button.setEnabled(valid)
            self.launch_button.setText("Restart with imported scene" if running else "Open MuJoCo scene")
            self._set_status("Click Restart to load the selected scene." if valid and running else
                             "Ready to load scene as supplied." if valid else "Select an existing MuJoCo scene XML.", error=not valid)
            return
        try:
            scenario = self.scenario()
        except ValueError as exc:
            self.preview.set_scenario(None)
            self._update_navigation_controls(None)
            self.summary.setText("Check scenario parameters")
            self._set_status(str(exc), error=True)
            self.launch_button.setEnabled(False)
            self.save_button.setEnabled(False)
            return
        self.preview.set_scenario(scenario)
        self._update_navigation_controls(scenario)
        self.summary.setText(f"{scenario.algorithm} maze · {scenario.rows}×{scenario.columns} cells · route {scenario.total_length:.1f} m" if isinstance(scenario, MazeScenario) else f"BSP dungeon · {scenario.room_count} {scenario.room_shape} rooms · {scenario.objects.count} boxes · route {scenario.total_length:.1f} m" if isinstance(scenario, DungeonScenario) else f"Closed loop · {scenario.total_length:.1f} m per lap · repeats" if scenario.closed else
                            f"{len(scenario.corridors)} corridors · {scenario.total_length:g} m total")
        if not isinstance(scenario, DungeonScenario) and scenario.objects.count:
            self.summary.setText(self.summary.text() + f" · {scenario.objects.count} boxes")
        running = self.process.state() != QProcess.ProcessState.NotRunning
        self.launch_button.setEnabled(True)
        if scenario.dynamics.count:
            self.summary.setText(self.summary.text() + f" · {scenario.dynamics.count} moving cylinders")
        self.launch_button.setText("Restart with selected scenario" if running else "Open MuJoCo simulation")
        self.save_button.setEnabled(True)
        self._set_status("MuJoCo is running the previous launch. Click Restart to apply the selected scenario." if running else
                         "Edited scenario · save to library to keep your changes." if self.dirty else
                         "Ready to simulate")

    def sample_scenic_scenario(self):
        seed, accepted = QInputDialog.getInt(
            self, "Sample Scenic corridors", "Sampling seed (same seed reproduces the same track):",
            getattr(self, "scenic_sampling_seed", 42), 0, 2147483647,
        )
        if not accepted or not self._discard_edits():
            return
        try:
            from ..scenarios.scenic_adapter import sample_scenic
            preset = sample_scenic(seed=seed)
            self.scenic_sampling_seed = seed
            # Select the matching category as well as the preset list.
            self.loading = True
            self.category_choice.setCurrentIndex(self.category_choice.findData("corridors"))
            self.loading = False
            self._add_preset(preset, "Scenic")
            self.dirty = True
            self.refresh()
            self._set_status(f"Scenic sample, seed {seed} · flat ground · shared corridor width. Save to library to keep it.")
        except (OSError, ValueError) as exc:
            self._set_status(str(exc), error=True)
            QMessageBox.warning(self, "Cannot sample Scenic scenario", str(exc))

    def import_config(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load experiment configuration", "", "TOML (*.toml)")
        if not path or not self._discard_edits():
            return
        try:
            self.apply_config(path)
        except (ValueError, OSError, TypeError) as exc:
            self._set_status(str(exc), error=True)
            QMessageBox.warning(self, "Cannot load configuration", str(exc))

    def apply_config(self, path):
        """Load through the shared schema; never execute controllers or export files."""
        from dataclasses import replace
        from ..configuration import load_config
        from ..execution import prepare_run
        config = load_config(path)
        # Inspection is permitted; loading a file does not approve Python execution.
        request = prepare_run(replace(config.run_options, trust_package=bool(config.run_options.package)))
        options = config.run_options
        if request.automatic and options.navigation not in (None, "auto"):
            automatic_mode = controller_mode(request.robot_path, request.scenario)
            if controller_mode(request.robot_path, request.scenario, options.navigation) != automatic_mode:
                raise ValueError(
                    f"The GUI selects navigation automatically from the robot and scenario ({automatic_mode}). "
                    f"This file overrides it with navigation={options.navigation!r}. "
                    "Set navigation to 'auto' or omit it to use this file in the GUI; "
                    "use the CLI or Python API to retain the override.")
        # Reject settings the widgets cannot represent instead of silently clamping.
        for field, widget in (("grid_resolution", self.grid_resolution),
                              ("navigation_clearance", self.navigation_clearance),
                              ("simulation_speed", self.simulation_speed),
                              ("footprint_margin", self.footprint_margin)):
            value = getattr(options, field)
            if value is not None and not widget.minimum() <= value <= widget.maximum():
                raise ValueError(f"{field}={value} is outside the GUI range {widget.minimum()}–{widget.maximum()}; use the Python API or CLI.")
        self.loading = True
        source = "scene" if request.scene_path else "robot" if request.package_mode == "robot" else "full" if request.package_path else "generated"
        self.source_choice.setCurrentIndex(self.source_choice.findData(source))
        if request.robot_path:
            self.robot_path.setText(str(request.robot_path))
        if request.scene_path:
            self.scene_path.setText(str(request.scene_path))
        if request.package_path:
            self.package_path.setText(str(request.package_path))
        self.menagerie_path.setText(str(options.menagerie or ""))
        self.config_run_directory = options.run_directory
        if request.preset:
            self._add_preset(request.preset, "TOML")
        self.loading = True
        self.auto_follow.setChecked(request.automatic)
        self.grid_resolution.setValue(options.grid_resolution if options.grid_resolution is not None else .25)
        self.navigation_clearance.setValue(options.navigation_clearance if options.navigation_clearance is not None else 0)
        self.simulation_speed.setValue(options.simulation_speed)
        self.automatic_footprint.setChecked(options.robot_radius is None)
        self.object_fields["robot_radius"].setEnabled(options.robot_radius is not None)
        self.footprint_margin.setValue(options.footprint_margin if options.footprint_margin is not None else .05)
        self.footprint_body.setText(options.robot_body or "")
        self.loading = False
        self.dirty = False
        self._source_changed()
        self.refresh()
        self._set_status(f"Loaded {config.path.name} · edit settings normally; exports remain explicit.")

    def import_scenario(self):
        path, _ = QFileDialog.getOpenFileName(self, "Import scenario", "", "Scenario JSON (*.json)")
        if not path:
            return
        try:
            preset = load_preset(path)
            if self._discard_edits():
                self._add_preset(preset, "Imported")
                self._set_status("Imported scenario · save to library to keep it between launches.")
        except (OSError, ValueError) as exc:
            self._set_status(str(exc), error=True)
            QMessageBox.warning(self, "Cannot import scenario", str(exc))

    def _add_preset(self, preset, origin):
        self.catalog.append((preset, origin))
        self._fill_presets("mazes" if isinstance(preset.scenario, MazeScenario) else "dungeons" if isinstance(preset.scenario, DungeonScenario) else "loops" if preset.scenario.closed else "corridors", selected=preset)

    def save_scenario(self):
        name, accepted = QInputDialog.getText(self, "Save scenario", "Scenario name:")
        if not accepted:
            return
        try:
            preset = ScenarioPreset(name.strip(), self.description.text(), self.scenario())
            path = save_preset(preset, self.library_directory)
            self._add_preset(preset, "Saved")
            self._set_status(f"Saved to {path}")
        except (OSError, ValueError) as exc:
            self._set_status(str(exc), error=True)
            QMessageBox.warning(self, "Cannot save scenario", str(exc))

    def launch(self):
        from ..execution import RunOptions, prepare_run
        try:
            source = self.source_choice.currentData()
            if source in ("full", "robot"):
                package_path = Path(self.package_path.text()).expanduser().resolve()
                with open_package(package_path, menagerie_directory=self.menagerie_path.text() or None) as experiment:
                    if experiment.mode != source and not (source == "full" and experiment.mode == "standalone"):
                        raise ValueError(f"This ZIP is a {experiment.mode} experiment. Select the matching source mode.")
                    preset = ScenarioPreset("Simulation", "", self.scenario(robot_path=experiment.model_path)) if source == "robot" else None
                    answer = QMessageBox.question(
                        self, "Trust experiment controller?",
                        f"Run Python from '{experiment.name}'?\n\n"
                        f"Controller: {experiment.controller_path.relative_to(experiment.root)}\n"
                        f"ZIP SHA-256: {experiment.digest}\n\n"
                        "This code can access your files and network. It runs in a separate process, "
                        "which is not a security sandbox. Only run packages you trust.",
                        QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
                        QMessageBox.StandardButton.Cancel)
                    if answer != QMessageBox.StandardButton.Yes:
                        return
                    options = RunOptions(package=package_path, scenario=preset,
                        robot_radius=preset.scenario.objects.robot_radius if preset else None,
                        menagerie=self.menagerie_path.text() or None, trust_package=True,
                        approved_sha256=experiment.digest,
                        run_directory=self.config_run_directory if experiment.mode == "standalone" else None)
            elif source == "scene":
                options = RunOptions(scene=self.scene_path.text())
            else:
                preset = ScenarioPreset("Simulation", "", self.scenario())
                automatic = self.auto_follow.isChecked()
                planning = self._update_navigation_controls(preset.scenario)
                options = RunOptions(scenario=preset, robot=self.robot_path.text(),
                    robot_radius=preset.scenario.objects.robot_radius, auto_follow=automatic,
                    grid_resolution=self.grid_resolution.value() if planning and self.grid_resolution.value() != .25 else None,
                    navigation_clearance=(self.navigation_clearance.value() or None) if planning else None,
                    simulation_speed=self.simulation_speed.value())
            from dataclasses import replace
            options = replace(options, simulation_speed=self.simulation_speed.value())
            request = prepare_run(options)
            command, pending_scenario = request.worker_request()
            executable, arguments = command[0], command[1:]
            run_directory = request.run_directory
        except (ValueError, OSError) as exc:
            self._set_status(str(exc), error=True)
            QMessageBox.warning(self, "Cannot start simulation", str(exc))
            return
        # Validate the replacement before stopping a working simulation.
        if self.process.state() != QProcess.ProcessState.NotRunning:
            self.stop_simulation()
            if self.process.state() != QProcess.ProcessState.NotRunning:
                self._set_status("MuJoCo is still stopping. Try restarting again in a moment.")
                return
        self.last_run_directory = run_directory
        self._monitor_buffer=""
        self._last_monitor_snapshot=None
        self.telemetry.setText("Live monitoring: starting…")
        self.pending_scenario = pending_scenario
        self.process.setProgram(executable)
        self.process.setArguments([*arguments,"--monitor-json"])
        self.last_error_output = ""
        self.stopping = False
        self.launch_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        self._set_status("Opening MuJoCo…")
        self.process.start()

    def _send_scenario(self):
        self.process.write(self.pending_scenario)
        self.process.closeWriteChannel()
        self.refresh()

    def _read_monitoring(self):
        import json
        from ..monitoring import MonitoringSnapshot,BodyTelemetry,format_monitoring
        self._monitor_buffer+=bytes(self.process.readAllStandardOutput()).decode('utf-8',errors='replace')
        while '\n' in self._monitor_buffer:
            line,self._monitor_buffer=self._monitor_buffer.split('\n',1)
            if not line.startswith('NAVPROBE_MONITOR '):
                continue
            try:
                values=json.loads(line[len('NAVPROBE_MONITOR '):])
                if values['robot']:
                    values['robot']=BodyTelemetry(**values['robot'])
                values['dynamic_obstacles']=tuple(BodyTelemetry(**obj) for obj in values['dynamic_obstacles'])
                snapshot=MonitoringSnapshot(**values)
                self._last_monitor_snapshot=snapshot
                text=format_monitoring(snapshot,include_obstacles=True)
                self.telemetry.setText(text)
            except (ValueError,KeyError,TypeError):
                continue
        self._monitor_buffer=self._monitor_buffer[-65536:]

    def _read_errors(self):
        self.last_error_output = (self.last_error_output +
                                 bytes(self.process.readAllStandardError()).decode("utf-8", errors="replace"))[-8000:]

    def _process_error(self, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.stop_button.setEnabled(False)
            self.refresh()
            self._set_status(f"Could not start MuJoCo: {self.process.errorString()}", error=True)

    def _simulation_finished(self, code, status):
        self._read_errors()
        self._read_monitoring()
        self.stop_button.setEnabled(False)
        self.refresh()
        if self.last_run_directory and self.last_run_directory.is_dir():
            self._set_status(f"Experiment files and outputs kept in {self.last_run_directory / 'experiment'}")
        failed=code != 0 or status == QProcess.ExitStatus.CrashExit
        if failed:
            self.telemetry.setText(self.telemetry.text()+"\nSimulation error" if not self.stopping else self.telemetry.text()+"\nInterrupted")
        if failed and not self.stopping:
            kind="crashed" if status == QProcess.ExitStatus.CrashExit else "exited unsuccessfully"
            message=f"MuJoCo worker {kind} (exit code {code})."
            self._set_status(message + " See the simulation error dialog for details.", error=True)
            snapshot=getattr(self,"_last_monitor_snapshot",None)
            if snapshot is not None:
                message+=f"\nLast measurements: {snapshot.status}, simulation time {snapshot.elapsed_time:.2f} s."
            output=self.last_error_output.strip()
            if output:
                message+="\n\nWorker stderr (may include unrelated startup warnings):\n"+output
            else:
                message+="\nNo diagnostic output was captured."
            if output and "libdecor" in output and "Cannot run simulation:" not in output:
                message+="\n\nThe libdecor lines concern window decorations and do not identify the cause of this exit."
            QMessageBox.warning(self, "Simulation error", message)

    def stop_simulation(self):
        self.stopping = True
        self.process.terminate()
        if not self.process.waitForFinished(1500):
            self.process.kill()
            self.process.waitForFinished(1500)

    def closeEvent(self, event):
        if not self._discard_edits():
            event.ignore()
            return
        if self.process.state() != QProcess.ProcessState.NotRunning:
            self.stop_simulation()
        event.accept()


def main(argv=None):
    if sys.platform.startswith("linux") and not (
        os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY") or os.environ.get("QT_QPA_PLATFORM")
    ):
        raise ValueError("A desktop display is required to open the scenario editor.")
    app = QApplication.instance() or QApplication(sys.argv if argv is None else argv)
    app.setStyle("Fusion")
    window = ScenarioWindow()
    window.show()
    return app.exec()
