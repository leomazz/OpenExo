"""Sensors page: three stacked plots (FSRs, hip encoders, motor torques).

Channel indices follow get_real_time_data() for bilateral_hip in
ExoCode/src/uart_commands.h (fsr-free branch):
    0 Motor Torque i*kt (R) 1 Desired Torque (R)
    2 Motor Torque i*kt (L) 3 Desired Torque (L)
    4 Hip Angle (R) [deg]   5 Toe FSR (R)
    6 Hip Angle (L) [deg]   7 Toe FSR (L)
    8 Heel FSR (R)          9 Heel FSR (L)
   10 Battery
Edit SUBPLOTS below if the firmware layout changes.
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

from utils import UIConfig, PlotConfig, create_separator, style_button


LEFT = "#1f77b4"
RIGHT = "#ff7f0e"

# (title, y label, [(legend, data index, colour, dashed), ...])
SUBPLOTS = [
    ("FSRs", "FSR", [
        ("Toe-left", 7, LEFT, False),
        ("Toe-right", 5, RIGHT, False),
        ("Heel-left", 9, LEFT, True),
        ("Heel-right", 8, RIGHT, True),
    ]),
    ("Encoders", "Hip angle (deg)", [
        ("Hip-left", 6, LEFT, False),
        ("Hip-right", 4, RIGHT, False),
    ]),
    ("Motor torques", "Torque (Nm)", [
        ("Desired-left", 3, LEFT, False),
        ("Desired-right", 1, RIGHT, False),
        ("Motor (i·kt)-left", 2, LEFT, True),
        ("Motor (i·kt)-right", 0, RIGHT, True),
    ]),
]


class SensorsPage(QtWidgets.QWidget):
    """Real-time view of FSRs, hip encoders and motor torques."""

    backRequested = QtCore.Signal()
    deviceStartRequested = QtCore.Signal()
    deviceStopRequested = QtCore.Signal()
    markTrialRequested = QtCore.Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("SensorsPage")
        self._is_plotting = False
        self._is_paused = False
        self._t0 = time.time()
        self._max_points = PlotConfig.RATE_HZ * PlotConfig.WINDOW_SECS
        self._t_vals = deque(maxlen=self._max_points)
        # one entry per curve: (index, curve, buffer, checkbox)
        self._channels = []
        self._build_ui()

    def _build_ui(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(UIConfig.MARGIN_PAGE, UIConfig.MARGIN_PAGE, UIConfig.MARGIN_PAGE, UIConfig.MARGIN_PAGE)
        layout.setSpacing(UIConfig.SPACING_LARGE)

        header = QtWidgets.QHBoxLayout()
        self.btn_back = QtWidgets.QPushButton("Back")
        self.btn_pause = QtWidgets.QPushButton("Pause")
        self.btn_mark = QtWidgets.QPushButton("Mark Trial (0)")
        for b in (self.btn_back, self.btn_pause, self.btn_mark):
            style_button(b, height=UIConfig.BTN_HEIGHT_MEDIUM, width=UIConfig.BTN_WIDTH_SMALL,
                         font_size=UIConfig.FONT_MEDIUM, padding="6px 12px")
        title = QtWidgets.QLabel("Sensors")
        f = title.font()
        f.setPointSize(UIConfig.FONT_TITLE)
        title.setFont(f)
        title.setAlignment(QtCore.Qt.AlignCenter)
        header.addWidget(self.btn_back)
        header.addStretch(1)
        header.addWidget(title, 1)
        header.addStretch(1)
        header.addWidget(self.btn_mark)
        header.addWidget(self.btn_pause)
        layout.addLayout(header)
        layout.addWidget(create_separator())

        self.graph = pg.GraphicsLayoutWidget()
        layout.addWidget(self.graph, 1)

        checks_row = QtWidgets.QHBoxLayout()
        first_plot = None
        for row, (sp_title, ylabel, curves) in enumerate(SUBPLOTS):
            plot = self.graph.addPlot(row=row, col=0)
            plot.setTitle(sp_title)
            plot.showGrid(x=True, y=True, alpha=PlotConfig.GRID_ALPHA)
            plot.setLabel("left", ylabel)
            if row == len(SUBPLOTS) - 1:
                plot.setLabel("bottom", "t (s)")
            plot.addLegend(offset=(10, 5))
            if first_plot is None:
                first_plot = plot
            else:
                plot.setXLink(first_plot)

            group = QtWidgets.QGroupBox(sp_title)
            gl = QtWidgets.QHBoxLayout(group)
            for name, idx, colour, dashed in curves:
                style = QtCore.Qt.DashLine if dashed else QtCore.Qt.SolidLine
                curve = plot.plot(pen=pg.mkPen(colour, width=PlotConfig.CURVE_WIDTH, style=style), name=name)
                chk = QtWidgets.QCheckBox(name)
                chk.setChecked(True)
                chk.toggled.connect(self._refresh_curves)
                gl.addWidget(chk)
                self._channels.append((idx, curve, deque(maxlen=self._max_points), chk))
            checks_row.addWidget(group)
        layout.addLayout(checks_row)

        self.btn_back.clicked.connect(self.backRequested.emit)
        self.btn_pause.clicked.connect(self._toggle_pause)
        self.btn_mark.clicked.connect(self.markTrialRequested.emit)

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
        if len(values) <= max(ch[0] for ch in self._channels):
            return
        try:
            samples = [float(values[ch[0]]) for ch in self._channels]
        except Exception:
            return
        self._t_vals.append(time.time() - self._t0)
        for (_idx, _curve, buf, _chk), v in zip(self._channels, samples):
            buf.append(v)
        self._refresh_curves()

    # -------------------------------------------------------------- helpers
    def _refresh_curves(self):
        for _idx, curve, buf, chk in self._channels:
            if chk.isChecked():
                curve.setData(self._t_vals, buf)
            else:
                curve.setData([], [])

    def _reset_plot_data(self):
        self._t_vals.clear()
        for _idx, curve, buf, _chk in self._channels:
            buf.clear()
            curve.setData([], [])

    def _toggle_pause(self):
        self._is_paused = not self._is_paused
        self.btn_pause.setText("Play" if self._is_paused else "Pause")
        if self._is_paused:
            self.deviceStopRequested.emit()
        else:
            self.deviceStartRequested.emit()
