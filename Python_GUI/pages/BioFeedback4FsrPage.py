"""Biofeedback page showing the four FSRs (toe/heel, left/right) at once.

Each curve reads one index of the real-time data vector. Default indices follow
get_real_time_data() for bilateral_hip in ExoCode/src/uart_commands.h:
    data[5] = right toe, data[7] = left toe, data[8] = right heel, data[9] = left heel.
Indices can be changed on screen for other exo configurations.
"""

import time
from collections import deque

try:
    from PySide6 import QtCore, QtWidgets
except ImportError as e:
    raise SystemExit("PySide6 is required. Install with: pip install PySide6") from e

try:
    import pyqtgraph as pg
except ImportError as e:
    raise SystemExit("pyqtgraph is required. Install with: pip install pyqtgraph") from e

from utils import UIConfig, PlotConfig, create_separator, create_section_label, style_button


# (label, default index, colour, dashed)
FSR_CHANNELS = [
    ("Toe-left", 7, "#1f77b4", False),
    ("Toe-right", 5, "#ff7f0e", False),
    ("Heel-left", 9, "#1f77b4", True),
    ("Heel-right", 8, "#ff7f0e", True),
]


class BioFeedback4FsrPage(QtWidgets.QWidget):
    """Biofeedback page with the four FSRs plotted together."""

    backRequested = QtCore.Signal()
    deviceStartRequested = QtCore.Signal()
    deviceStopRequested = QtCore.Signal()
    recalibrateFSRRequested = QtCore.Signal()
    markTrialRequested = QtCore.Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("BioFeedback4FsrPage")
        self._is_plotting = False
        self._is_paused = False
        self._target_value = None
        self._target_channel = 0
        self._targets_reached = 0
        self._above_goal = False

        self._t0 = time.time()
        self._max_points = PlotConfig.RATE_HZ * PlotConfig.WINDOW_SECS
        self._t_vals = deque(maxlen=self._max_points)
        self._ch_vals = [deque(maxlen=self._max_points) for _ in FSR_CHANNELS]
        self._target_vals = deque(maxlen=self._max_points)

        self._build_ui()

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(UIConfig.MARGIN_PAGE, UIConfig.MARGIN_PAGE, UIConfig.MARGIN_PAGE, UIConfig.MARGIN_PAGE)
        layout.setSpacing(UIConfig.SPACING_LARGE)

        header = QtWidgets.QHBoxLayout()
        self.btn_back = QtWidgets.QPushButton("Back")
        style_button(self.btn_back, height=UIConfig.BTN_HEIGHT_MEDIUM, width=UIConfig.BTN_WIDTH_SMALL,
                     font_size=UIConfig.FONT_MEDIUM, padding="6px 12px")
        header.addWidget(self.btn_back)

        title = QtWidgets.QLabel("Biofeedback - 4 FSRs")
        f = title.font()
        f.setPointSize(UIConfig.FONT_TITLE)
        title.setFont(f)
        title.setAlignment(QtCore.Qt.AlignCenter)
        header.addStretch(1)
        header.addWidget(title, 1)
        header.addStretch(1)

        self.btn_pause = QtWidgets.QPushButton("Pause")
        style_button(self.btn_pause, height=UIConfig.BTN_HEIGHT_MEDIUM, width=UIConfig.BTN_WIDTH_SMALL,
                     font_size=UIConfig.FONT_MEDIUM, padding="6px 12px")
        header.addWidget(self.btn_pause)
        layout.addLayout(header)
        layout.addWidget(create_separator())

        # Plot with the four FSR curves + target line
        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=PlotConfig.GRID_ALPHA)
        self.plot.setLabel("left", "FSR Value")
        self.plot.setLabel("bottom", "t (s)")
        self.plot.addLegend()
        self._curves = []
        for label, _idx, colour, dashed in FSR_CHANNELS:
            style = QtCore.Qt.DashLine if dashed else QtCore.Qt.SolidLine
            pen = pg.mkPen(colour, width=PlotConfig.CURVE_WIDTH, style=style)
            self._curves.append(self.plot.plot(pen=pen, name=label))
        self._curve_target = self.plot.plot(
            pen=pg.mkPen("r", width=2, style=QtCore.Qt.DotLine), name="Target")
        layout.addWidget(self.plot, 1)

        info_row = QtWidgets.QHBoxLayout()
        self.lbl_targets = QtWidgets.QLabel("Targets Reached: 0")
        self.lbl_target_value = QtWidgets.QLabel("No target set")
        info_row.addWidget(self.lbl_targets)
        info_row.addStretch(1)
        info_row.addWidget(self.lbl_target_value)
        layout.addLayout(info_row)

        # Channel selection: show/hide + data index for each FSR
        layout.addWidget(create_separator())
        layout.addWidget(create_section_label("FSRs"))
        grid = QtWidgets.QGridLayout()
        self._checks = []
        self._spins = []
        for i, (label, idx, _colour, _dashed) in enumerate(FSR_CHANNELS):
            chk = QtWidgets.QCheckBox(label)
            chk.setChecked(True)
            spin = QtWidgets.QSpinBox()
            spin.setRange(0, 15)  # RtBridge delivers 16 values
            spin.setValue(idx)
            spin.setPrefix("data[")
            spin.setSuffix("]")
            spin.setMinimumWidth(90)
            grid.addWidget(chk, 0, 2 * i)
            grid.addWidget(spin, 0, 2 * i + 1)
            chk.toggled.connect(self._on_visibility_changed)
            spin.valueChanged.connect(self._reset_plot_data)
            self._checks.append(chk)
            self._spins.append(spin)
        layout.addLayout(grid)

        # Target / trial controls
        layout.addWidget(create_separator())
        layout.addWidget(create_section_label("Controls"))
        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel("Target signal"))
        self.cmb_target = QtWidgets.QComboBox()
        self.cmb_target.addItems([c[0] for c in FSR_CHANNELS])
        controls.addWidget(self.cmb_target)
        self.btn_set_target = QtWidgets.QPushButton("Set Target Value")
        self.btn_reset_target = QtWidgets.QPushButton("Reset Target")
        self.btn_reset_target.setEnabled(False)
        self.btn_mark = QtWidgets.QPushButton("Mark Trial (0)")
        self.btn_recal_fsr = QtWidgets.QPushButton("Recalibrate FSRs")
        for b in (self.btn_set_target, self.btn_reset_target, self.btn_mark, self.btn_recal_fsr):
            style_button(b, height=UIConfig.BTN_HEIGHT_MEDIUM, width=UIConfig.BTN_WIDTH_MEDIUM,
                         font_size=UIConfig.FONT_MEDIUM, padding="6px 12px")
            controls.addWidget(b)
        controls.addStretch(1)
        layout.addLayout(controls)

        self.btn_back.clicked.connect(self.backRequested.emit)
        self.btn_pause.clicked.connect(self._toggle_pause)
        self.btn_set_target.clicked.connect(self._on_set_target)
        self.btn_reset_target.clicked.connect(self._on_reset_target)
        self.btn_mark.clicked.connect(self.markTrialRequested.emit)
        self.btn_recal_fsr.clicked.connect(self.recalibrateFSRRequested.emit)
        self.cmb_target.currentIndexChanged.connect(self._on_target_channel_changed)

    # ------------------------------------------------------- MainWindow API
    def start_plotting(self):
        self._is_plotting = True
        self._t0 = time.time()
        self._reset_plot_data()

    def stop_plotting(self):
        self._is_plotting = False

    def update_mark_count(self, count: int):
        try:
            self.btn_mark.setText(f"Mark Trial ({count})")
        except Exception:
            pass

    def apply_values(self, values: list):
        if not self._is_plotting or not values:
            return
        idxs = [s.value() for s in self._spins]
        if len(values) <= max(idxs):
            return
        try:
            samples = [float(values[i]) for i in idxs]
        except Exception:
            return

        self._t_vals.append(time.time() - self._t0)
        for buf, v in zip(self._ch_vals, samples):
            buf.append(v)
        self._target_vals.append(self._target_value if self._target_value is not None else float("nan"))

        for curve, chk, buf in zip(self._curves, self._checks, self._ch_vals):
            if chk.isChecked():
                curve.setData(self._t_vals, buf)
        self._curve_target.setData(self._t_vals, self._target_vals)

        if self._target_value is not None:
            val = samples[self._target_channel]
            if val > self._target_value and not self._above_goal:
                self._above_goal = True
                self._targets_reached += 1
                self._update_targets_label()
                QtWidgets.QApplication.beep()
                self._flash_success()
            elif val <= self._target_value:
                self._above_goal = False

    # -------------------------------------------------------------- slots
    def _on_visibility_changed(self):
        for curve, chk, buf in zip(self._curves, self._checks, self._ch_vals):
            if chk.isChecked():
                curve.setData(self._t_vals, buf)
            else:
                curve.setData([], [])

    def _on_target_channel_changed(self, index: int):
        self._target_channel = int(index)
        self._above_goal = False
        self._update_target_label()

    def _toggle_pause(self):
        self._is_paused = not self._is_paused
        self.btn_pause.setText("Play" if self._is_paused else "Pause")
        if self._is_paused:
            self.deviceStopRequested.emit()
        else:
            self.deviceStartRequested.emit()

    def _on_set_target(self):
        value, ok = QtWidgets.QInputDialog.getDouble(
            self, "Set Target Value", "Target value:", 0.5, -100000.0, 100000.0, 3)
        if ok:
            self._target_value = float(value)
            self._above_goal = False
            self._update_target_label()
            self.btn_reset_target.setEnabled(True)

    def _on_reset_target(self):
        self._target_value = None
        self._above_goal = False
        self._update_target_label()
        self.btn_reset_target.setEnabled(False)

    def _reset_plot_data(self):
        self._t_vals.clear()
        self._target_vals.clear()
        for buf, curve in zip(self._ch_vals, self._curves):
            buf.clear()
            curve.setData([], [])
        self._curve_target.setData([], [])

    def _update_target_label(self):
        if self._target_value is None:
            self.lbl_target_value.setText("No target set")
        else:
            name = FSR_CHANNELS[self._target_channel][0]
            self.lbl_target_value.setText(f"Target ({name}): {self._target_value:.3f}")

    def _update_targets_label(self):
        self.lbl_targets.setText(f"Targets Reached: {self._targets_reached}")

    def _flash_success(self):
        window = self.window()
        target = window if window else self
        target.setStyleSheet("QMainWindow, QWidget { background-color: #2e7d32; }")
        QtCore.QTimer.singleShot(600, lambda: target.setStyleSheet(""))
