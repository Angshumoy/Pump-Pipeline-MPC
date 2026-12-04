import sys
import csv
from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QFileDialog, QVBoxLayout,
    QHBoxLayout, QGridLayout, QLabel, QPushButton, QSlider,
    QComboBox, QMessageBox, QFrame
)
import pyqtgraph as pg


APP_TITLE = "Pump–Pipeline MPC | Simulation Monitor"


class MetricCard(QFrame):
    def __init__(self, title, unit):
        super().__init__()
        self.setObjectName("metricCard")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 10, 14, 10)
        self.title = QLabel(title.upper())
        self.title.setObjectName("metricTitle")
        self.value = QLabel("--")
        self.value.setObjectName("metricValue")
        self.unit = QLabel(unit)
        self.unit.setObjectName("metricUnit")
        layout.addWidget(self.title)
        layout.addWidget(self.value)
        layout.addWidget(self.unit)

    def set_value(self, value):
        self.value.setText(value)


class PumpPipelineDashboard(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1450, 900)

        self.data = None
        self.index = 0
        self.playing = False
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.advance)

        self._build_ui()
        self._apply_style()

        # Load the expected project CSV automatically if it is beside this script.
        candidate = Path(__file__).resolve().with_name("simulation_results.csv")
        if candidate.exists():
            self.load_csv(candidate)

    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(22, 18, 22, 18)
        outer.setSpacing(14)

        header = QHBoxLayout()
        title_box = QVBoxLayout()
        title = QLabel("PUMP–PIPELINE MPC")
        title.setObjectName("mainTitle")
        subtitle = QLabel("Pressure regulation • Simulink simulation playback")
        subtitle.setObjectName("subtitle")
        title_box.addWidget(title)
        title_box.addWidget(subtitle)
        header.addLayout(title_box)
        header.addStretch()

        self.status = QLabel("●  NO DATA LOADED")
        self.status.setObjectName("status")
        header.addWidget(self.status)
        self.open_btn = QPushButton("Load CSV")
        self.open_btn.clicked.connect(self.open_csv)
        header.addWidget(self.open_btn)
        outer.addLayout(header)

        metrics = QGridLayout()
        metrics.setSpacing(12)
        self.pressure_card = MetricCard("Pressure", "kPa")
        self.flow_card = MetricCard("Actual flow", "L/s")
        self.demand_card = MetricCard("Demand", "L/s")
        self.pump_card = MetricCard("Pump command", "normalized")
        for col, card in enumerate((
            self.pressure_card, self.flow_card,
            self.demand_card, self.pump_card
        )):
            metrics.addWidget(card, 0, col)
        outer.addLayout(metrics)

        plots = QGridLayout()
        plots.setSpacing(12)

        self.pressure_plot = self._make_plot("PRESSURE RESPONSE", "Pressure", "kPa")
        self.flow_plot = self._make_plot("FLOW TRACKING", "Flow", "L/s")
        self.pump_plot = self._make_plot("PUMP CONTROL ACTION", "Pump command", "Normalized command")

        self.pressure_curve = self.pressure_plot.plot(
            pen=pg.mkPen("#42c7b7", width=2.5), name="Pressure"
        )
        self.flow_curve = self.flow_plot.plot(
            pen=pg.mkPen("#42c7b7", width=2.5), name="Actual flow"
        )
        self.demand_curve = self.flow_plot.plot(
            pen=pg.mkPen("#f2b84b", width=2, style=Qt.PenStyle.DashLine),
            name="Demand"
        )
        self.pump_curve = self.pump_plot.plot(
            pen=pg.mkPen("#a78bfa", width=2.5), name="Pump command"
        )

        self.pressure_cursor = pg.InfiniteLine(
            angle=90, movable=False, pen=pg.mkPen("#e6edf3", width=1, style=Qt.PenStyle.DotLine)
        )
        self.flow_cursor = pg.InfiniteLine(
            angle=90, movable=False, pen=pg.mkPen("#e6edf3", width=1, style=Qt.PenStyle.DotLine)
        )
        self.pump_cursor = pg.InfiniteLine(
            angle=90, movable=False, pen=pg.mkPen("#e6edf3", width=1, style=Qt.PenStyle.DotLine)
        )
        for plot, cursor in (
            (self.pressure_plot, self.pressure_cursor),
            (self.flow_plot, self.flow_cursor),
            (self.pump_plot, self.pump_cursor)
        ):
            plot.addItem(cursor)
        plots.addWidget(self.pressure_plot, 0, 0)
        plots.addWidget(self.flow_plot, 0, 1)
        plots.addWidget(self.pump_plot, 1, 0, 1, 2)
        outer.addLayout(plots, stretch=1)

        controls = QFrame()
        controls.setObjectName("controlPanel")
        control_layout = QVBoxLayout(controls)
        control_layout.setContentsMargins(14, 10, 14, 10)

        row = QHBoxLayout()
        self.play_btn = QPushButton("▶  Play")
        self.play_btn.setEnabled(False)
        self.play_btn.clicked.connect(self.toggle_play)
        self.reset_btn = QPushButton("↺  Reset")
        self.reset_btn.setEnabled(False)
        self.reset_btn.clicked.connect(self.reset)
        row.addWidget(self.play_btn)
        row.addWidget(self.reset_btn)

        row.addSpacing(12)
        row.addWidget(QLabel("Playback speed"))
        self.speed = QComboBox()
        self.speed.addItems(["0.5×", "1×", "2×", "4×"])
        self.speed.setCurrentText("1×")
        self.speed.currentTextChanged.connect(self.update_speed)
        row.addWidget(self.speed)
        row.addStretch()
        self.time_label = QLabel("t = -- s")
        self.time_label.setObjectName("timeLabel")
        row.addWidget(self.time_label)
        control_layout.addLayout(row)

        self.scrubber = QSlider(Qt.Orientation.Horizontal)
        self.scrubber.setRange(0, 0)
        self.scrubber.setEnabled(False)
        self.scrubber.valueChanged.connect(self.scrub)
        control_layout.addWidget(self.scrubber)
        outer.addWidget(controls)

        footer = QLabel(
            "Recorded simulation playback • Demand is the disturbance input logged from Simulink; "
            "this dashboard does not yet send control commands back to the model."
        )
        footer.setObjectName("footer")
        outer.addWidget(footer)

    def _make_plot(self, title, y_label, units):
        plot = pg.PlotWidget()
        plot.setBackground("#111923")
        plot.setTitle(title, color="#dce6ef", size="11pt")
        plot.setLabel("bottom", "Time", units="s")
        plot.setLabel("left", y_label, units=units)
        plot.showGrid(x=True, y=True, alpha=0.22)
        plot.getAxis("left").setTextPen("#aab8c5")
        plot.getAxis("bottom").setTextPen("#aab8c5")
        plot.getAxis("left").setPen("#526170")
        plot.getAxis("left").enableAutoSIPrefix(False)
        plot.getAxis("bottom").setPen("#526170")
        plot.addLegend(offset=(10, 10))
        plot.setMinimumHeight(210)
        return plot

    def _apply_style(self):
        self.setStyleSheet("""
            QMainWindow, QWidget { background: #0b1118; color: #e6edf3; }
            QLabel#mainTitle { font-size: 23px; font-weight: 700; letter-spacing: 1px; }
            QLabel#subtitle, QLabel#footer { color: #93a4b5; }
            QLabel#status { color: #f2b84b; font-weight: 700; padding: 8px; }
            QFrame#metricCard, QFrame#controlPanel {
                background: #151f2b; border: 1px solid #283747; border-radius: 10px;
            }
            QLabel#metricTitle { color: #91a3b5; font-size: 10px; font-weight: 700; }
            QLabel#metricValue { color: #f1f5f9; font-size: 25px; font-weight: 700; }
            QLabel#metricUnit { color: #93a4b5; font-size: 11px; }
            QLabel#timeLabel { color: #42c7b7; font-weight: 700; min-width: 90px; }
            QPushButton, QComboBox {
                background: #223244; color: #edf4fa; border: 1px solid #3b5065;
                border-radius: 6px; padding: 8px 13px; min-height: 20px;
            }
            QPushButton:hover { background: #2d4359; }
            QPushButton:disabled { color: #687888; background: #18232e; }
            QSlider::groove:horizontal { height: 6px; background: #344657; border-radius: 3px; }
            QSlider::sub-page:horizontal { background: #42c7b7; border-radius: 3px; }
            QSlider::handle:horizontal {
                background: #e6edf3; width: 14px; margin: -5px 0; border-radius: 7px;
            }
        """)

    def open_csv(self):
        filename, _ = QFileDialog.getOpenFileName(
            self, "Open simulation CSV", str(Path.home()), "CSV files (*.csv)"
        )
        if filename:
            self.load_csv(Path(filename))

    def load_csv(self, path):
        try:
            with open(path, "r", newline="", encoding="utf-8-sig") as f:
                reader = csv.DictReader(f)
                required = [
                    "Time_s", "Pressure_kPa", "Flow_Lps",
                    "Demand_Lps", "Pump_Command"
                ]
                if not reader.fieldnames or not set(required).issubset(reader.fieldnames):
                    raise ValueError("CSV must contain: " + ", ".join(required))
                rows = list(reader)

            if not rows:
                raise ValueError("The CSV contains no data rows.")

            values = {key: np.asarray([float(row[key]) for row in rows], dtype=float)
                      for key in required}
            if not all(np.all(np.isfinite(v)) for v in values.values()):
                raise ValueError("CSV contains non-finite values.")
            if np.any(np.diff(values["Time_s"]) < 0):
                raise ValueError("Time_s must be in ascending order.")

            self.data = values
            self.index = 0
            self.pressure_curve.setData(values["Time_s"], values["Pressure_kPa"])
            self.flow_curve.setData(values["Time_s"], values["Flow_Lps"])
            self.demand_curve.setData(values["Time_s"], values["Demand_Lps"])
            self.pump_curve.setData(values["Time_s"], values["Pump_Command"])

            self.scrubber.blockSignals(True)
            self.scrubber.setRange(0, len(values["Time_s"]) - 1)
            self.scrubber.setValue(0)
            self.scrubber.blockSignals(False)

            for widget in (self.play_btn, self.reset_btn, self.scrubber):
                widget.setEnabled(True)

            self.status.setText(f"●  LOADED  |  {Path(path).name}  |  {len(rows)} samples")
            self.status.setStyleSheet("color: #42c7b7; font-weight: 700; padding: 8px;")
            self.update_frame(0)
            self.pressure_plot.enableAutoRange()
            self.flow_plot.enableAutoRange()
            self.pump_plot.enableAutoRange()
        except Exception as exc:
            QMessageBox.critical(self, "CSV loading error", str(exc))

    def update_frame(self, idx):
        if self.data is None:
            return
        self.index = max(0, min(idx, len(self.data["Time_s"]) - 1))
        t = self.data["Time_s"][self.index]
        self.pressure_card.set_value(f'{self.data["Pressure_kPa"][self.index]:.3f}')
        self.flow_card.set_value(f'{self.data["Flow_Lps"][self.index]:.3f}')
        self.demand_card.set_value(f'{self.data["Demand_Lps"][self.index]:.3f}')
        self.pump_card.set_value(f'{self.data["Pump_Command"][self.index]:.4f}')
        self.time_label.setText(f"t = {t:.2f} s")
        for cursor in (self.pressure_cursor, self.flow_cursor, self.pump_cursor):
            cursor.setValue(t)
        self.scrubber.blockSignals(True)
        self.scrubber.setValue(self.index)
        self.scrubber.blockSignals(False)

    def toggle_play(self):
        if self.data is None:
            return
        if self.playing:
            self.pause()
        else:
            if self.index >= len(self.data["Time_s"]) - 1:
                self.update_frame(0)
            self.playing = True
            self.play_btn.setText("Ⅱ  Pause")
            self.update_speed()
            self.timer.start()

    def pause(self):
        self.playing = False
        self.timer.stop()
        self.play_btn.setText("▶  Play")

    def advance(self):
        if self.data is None:
            return
        next_idx = self.index + 1
        if next_idx >= len(self.data["Time_s"]):
            self.pause()
            return
        self.update_frame(next_idx)

    def update_speed(self, *_):
        if self.data is None:
            return
        if self.playing:
            multiplier = float(self.speed.currentText().replace("×", ""))
            self.timer.setInterval(max(1, int(1000 / (20 * multiplier))))

    def scrub(self, value):
        if self.data is not None:
            self.pause()
            self.update_frame(value)

    def reset(self):
        self.pause()
        self.update_frame(0)


def main():
    pg.setConfigOptions(antialias=True)
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = PumpPipelineDashboard()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
