import os
os.environ.setdefault('GSETTINGS_BACKEND', 'memory')
os.environ.setdefault('QT_QPA_PLATFORMTHEME', 'generic')

import sys
import csv
from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt, QTimer, QThread, Signal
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


class LiveSimulationWorker(QThread):
    """Runs the nonlinear MPC model through MATLAB Engine off the GUI thread."""
    completed = Signal(object)
    failed = Signal(str)

    def __init__(self, project_dir, demand_lps):
        super().__init__()
        self.project_dir = str(project_dir)
        self.demand_lps = float(demand_lps)

    def run(self):
        eng = None
        try:
            import matlab.engine

            eng = matlab.engine.start_matlab()
            eng.cd(self.project_dir, nargout=0)

            # Prepare model parameters and load the independent live model.
            eng.eval("run('MPC_Model_Development.m');", nargout=0)
            eng.eval("run('Scaled_MPC_Model_Development.m');", nargout=0)
            eng.eval("""
                load_system('ClosedLoop_MPC_Live');
                assignin('base','Qd_live', DEMAND_VALUE);
            """.replace("DEMAND_VALUE", repr(self.demand_lps / 1000.0)), nargout=0)

            # Add logging taps once. The original plant/controller wiring is untouched.
            eng.eval(r"""
                mdl = 'ClosedLoop_MPC_Live';
                taps = {
                    'Integrator',       'P_signal',  [1080 100 1160 130];
                    'Integrator1',      'Q_signal',  [1080 160 1160 190];
                    'Demand_Input',     'Qd_signal', [1080 220 1160 250];
                    'MATLAB Function1', 'N_signal',  [1080 280 1160 310]
                };

                for k = 1:size(taps,1)
                    sink = [mdl '/' taps{k,2} '_Log'];
                    if getSimulinkBlockHandle(sink) == -1
                        add_block('simulink/Sinks/To Workspace', sink, ...
                            'VariableName', taps{k,2}, ...
                            'SaveFormat', 'Timeseries', ...
                            'Position', taps{k,3});
                        src = [mdl '/' taps{k,1}];
                        ph = get_param(src,'PortHandles');
                        sh = get_param(sink,'PortHandles');
                        add_line(mdl, ph.Outport(1), sh.Inport(1), ...
                            'autorouting','on');
                    end
                end

                set_param(mdl,'StopTime','40');
                simOut = sim(mdl,'ReturnWorkspaceOutputs','on');

                loggedNames = simOut.who;
                requiredNames = {'P_signal','Q_signal','Qd_signal','N_signal'};
                missingNames = requiredNames(~ismember(requiredNames, loggedNames));
                if ~isempty(missingNames)
                    error('MPCDashboard:MissingLogs', ...
                        'Missing Simulink logs: %s. Check To Workspace taps.', ...
                        strjoin(missingNames, ', '));
                end

                pTS  = simOut.get('P_signal');
                qTS  = simOut.get('Q_signal');
                qdTS = simOut.get('Qd_signal');
                nTS  = simOut.get('N_signal');

                t_data = pTS.Time(:);
                p_data = squeeze(pTS.Data);
                q_data = squeeze(qTS.Data);
                qd_data = squeeze(qdTS.Data);
                n_data = squeeze(nTS.Data);

                % Convert SI units for the dashboard.
                p_data = p_data(:) ./ 1000;
                q_data = q_data(:) .* 1000;
                qd_data = qd_data(:) .* 1000;
                n_data = n_data(:);
            """, nargout=0)

            result = {
                "Time_s": np.asarray(eng.workspace["t_data"], dtype=float).reshape(-1),
                "Pressure_kPa": np.asarray(eng.workspace["p_data"], dtype=float).reshape(-1),
                "Flow_Lps": np.asarray(eng.workspace["q_data"], dtype=float).reshape(-1),
                "Demand_Lps": np.asarray(eng.workspace["qd_data"], dtype=float).reshape(-1),
                "Pump_Command": np.asarray(eng.workspace["n_data"], dtype=float).reshape(-1),
            }

            # Align arrays defensively if Simulink logs have slightly different lengths.
            n = min(len(v) for v in result.values())
            result = {k: v[:n] for k, v in result.items()}
            if n < 2:
                raise RuntimeError("Simulink returned fewer than two logged samples.")
            if not all(np.all(np.isfinite(v)) for v in result.values()):
                raise RuntimeError("Simulink returned non-finite logged values.")

            self.completed.emit(result)
        except Exception as exc:
            self.failed.emit(str(exc))
        finally:
            if eng is not None:
                try:
                    eng.quit()
                except Exception:
                    pass


class PumpPipelineDashboard(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1450, 900)

        self.data = None
        self.index = 0
        self.playing = False
        self.live_worker = None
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

        # Interactive MPC run controls.
        live_panel = QFrame()
        live_panel.setObjectName("controlPanel")
        live_layout = QHBoxLayout(live_panel)
        live_layout.setContentsMargins(14, 8, 14, 8)
        live_title = QLabel("MPC DEMAND INPUT")
        live_title.setStyleSheet("font-weight: 700; color: #91a3b5;")
        live_layout.addWidget(live_title)
        live_layout.addWidget(QLabel("Demand (L/s)"))
        self.demand_slider = QSlider(Qt.Orientation.Horizontal)
        self.demand_slider.setRange(500, 1500)
        self.demand_slider.setValue(1000)
        self.demand_slider.setMinimumWidth(220)
        self.demand_slider.valueChanged.connect(self.update_demand_label)
        live_layout.addWidget(self.demand_slider, stretch=1)
        self.demand_value_label = QLabel("1.00 L/s")
        self.demand_value_label.setMinimumWidth(75)
        live_layout.addWidget(self.demand_value_label)
        self.run_live_btn = QPushButton("▶  Run MPC in Simulink")
        self.run_live_btn.clicked.connect(self.run_live_simulation)
        live_layout.addWidget(self.run_live_btn)
        outer.addWidget(live_panel)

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
            "Playback mode: load a recorded CSV. Interactive mode: set demand and run the "
            "nonlinear MPC model in Simulink; the returned simulation is plotted here."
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


    def update_demand_label(self, value):
        self.demand_value_label.setText(f"{value / 1000:.2f} L/s")

    def run_live_simulation(self):
        if self.live_worker is not None and self.live_worker.isRunning():
            return

        self.pause()
        project_dir = Path(__file__).resolve().parent
        self.run_live_btn.setEnabled(False)
        self.run_live_btn.setText("Running Simulink...")
        self.status.setText("●  RUNNING NONLINEAR MPC IN MATLAB")
        self.status.setStyleSheet("color: #f2b84b; font-weight: 700; padding: 8px;")

        self.live_worker = LiveSimulationWorker(
            project_dir, self.demand_slider.value() / 1000.0
        )
        self.live_worker.completed.connect(self.on_live_simulation_complete)
        self.live_worker.failed.connect(self.on_live_simulation_failed)
        self.live_worker.start()

    def on_live_simulation_complete(self, values):
        self.run_live_btn.setEnabled(True)
        self.run_live_btn.setText("▶  Run MPC in Simulink")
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

        self.status.setText(
            f"●  SIMULINK RUN COMPLETE  |  {len(values['Time_s'])} samples"
        )
        self.status.setStyleSheet("color: #42c7b7; font-weight: 700; padding: 8px;")
        self.update_frame(0)
        self.pressure_plot.enableAutoRange()
        self.flow_plot.enableAutoRange()
        self.pump_plot.enableAutoRange()

        # Automatically animate the newly returned simulation.
        self.playing = True
        self.play_btn.setText("Ⅱ  Pause")
        self.update_speed()
        self.timer.start()

    def on_live_simulation_failed(self, message):
        self.run_live_btn.setEnabled(True)
        self.run_live_btn.setText("▶  Run MPC in Simulink")
        self.status.setText("●  SIMULINK RUN FAILED")
        self.status.setStyleSheet("color: #ff7373; font-weight: 700; padding: 8px;")
        QMessageBox.critical(
            self, "MATLAB / Simulink error",
            "The MPC simulation could not be completed:\n\n" + message
        )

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

    def closeEvent(self, event):
        self.pause()
        if self.live_worker is not None and self.live_worker.isRunning():
            self.live_worker.wait()
        event.accept()


def main():
    pg.setConfigOptions(antialias=True)
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = PumpPipelineDashboard()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
