"""
FSR-free: standing calibration dialog.

Counts down while the person stands still (FSR + standing posture window on
the Teensy), then waits for the result sent by the Teensy and shows it.
"""
from PySide6 import QtCore, QtWidgets

CAL_WINDOW_S = 5          # FSR._cal_time on the Teensy
RESULT_TIMEOUT_S = 6      # wait for the result after the countdown


class CalibrationDialog(QtWidgets.QDialog):
    def __init__(self, parent=None, start_delay_s: float = 0.0):
        super().__init__(parent)
        self.setWindowTitle("Calibração em pé (FSR + quadril)")
        self.setModal(False)
        self.setMinimumWidth(420)

        self._title = QtWidgets.QLabel()
        self._title.setAlignment(QtCore.Qt.AlignCenter)
        f = self._title.font(); f.setPointSize(f.pointSize() + 6); f.setBold(True)
        self._title.setFont(f)

        self._text = QtWidgets.QLabel()
        self._text.setAlignment(QtCore.Qt.AlignCenter)
        self._text.setWordWrap(True)

        self._btn = QtWidgets.QPushButton("Fechar")
        self._btn.clicked.connect(self.close)

        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(self._title)
        lay.addWidget(self._text)
        lay.addWidget(self._btn)

        # start_delay_s: time before the Teensy window starts (Start Trial waits ~1 s)
        self._remaining = CAL_WINDOW_S + start_delay_s
        self._waiting = False
        self._done = False
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(250)
        self._wait_left = RESULT_TIMEOUT_S
        self._show_countdown()

    def _show_countdown(self):
        self._title.setStyleSheet("")
        self._title.setText(f"Fique parado em pé: {max(0, int(self._remaining + 0.99))} s")
        self._text.setText("Peso nos dois pés, olhando para frente, sem mexer as pernas.")

    def _tick(self):
        if self._done:
            return
        if not self._waiting:
            self._remaining -= 0.25
            if self._remaining > 0:
                self._show_countdown()
                return
            self._waiting = True
            self._title.setText("Aguardando resultado...")
            self._text.setText("Pode continuar parado mais um instante.")
            return
        self._wait_left -= 0.25
        if self._wait_left <= 0:
            self._done = True
            self._timer.stop()
            self._title.setText("Sem resposta da Teensy")
            self._title.setStyleSheet("color: #e0a030;")
            self._text.setText("O resultado não chegou. Confira a conexão e o firmware "
                               "(Teensy e Nano atualizados) ou refaça a calibração.")

    @QtCore.Slot(dict)
    def show_result(self, result: dict):
        """result = {'left': {...} or None, 'right': {...} or None} from RtBridge."""
        if self._done:
            return
        self._done = True
        self._timer.stop()
        problems = []
        for key, name in (("left", "esquerdo"), ("right", "direito")):
            s = result.get(key)
            if s is None:
                continue
            if not s["heel_ok"]:
                problems.append(f"FSR calcanhar {name}: sem carga (sensor solto ou sem peso?)")
            if not s["toe_ok"]:
                problems.append(f"FSR dedo {name}: sem carga (sensor solto ou sem peso?)")
            if not s["still_ok"]:
                problems.append(f"Quadril {name} mexeu {s['hip_std_deg']:.1f}° (máx. 2°)")
        if problems:
            self._title.setText("Calibração com problema — refaça")
            self._title.setStyleSheet("color: #e05050;")
            self._text.setText("\n".join(problems))
        else:
            self._title.setText("Calibração OK")
            self._title.setStyleSheet("color: #40b040;")
            stds = [f"{n} {result[k]['hip_std_deg']:.1f}°" for k, n in (("left", "E"), ("right", "D")) if result.get(k)]
            self._text.setText("FSRs e postura em pé registrados. Variação do quadril: " + ", ".join(stds))
