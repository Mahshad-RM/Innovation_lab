import sys
import threading
from PyQt5.QtWidgets import (QApplication, QMainWindow, QStackedWidget, QWidget,
                             QVBoxLayout, QHBoxLayout, QLabel, QComboBox,
                             QPushButton, QTextEdit, QGroupBox, QCheckBox,
                             QSpinBox, QProgressBar, QTabWidget, QSizePolicy)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from tm_packet import TMSVR, TMSCT
from DynamixerControl import DynamixelController
from color_sensor import run_detection_loop, stop_sensor
from rich_logging_format import rich_logger
from techman_trajectory import TM12X

log = rich_logger()


class RobotHMI(QMainWindow):
    # Signal for updating cycle progress: (current_cycle, total_cycles, message)
    update_progress = pyqtSignal(int, int, str)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("TM12X Robot Control")
        self.setGeometry(100, 100, 900, 700)

        # Apply a global stylesheet for unified look and feel
        self.setStyleSheet("""
            QWidget {
                font-family: 'Segoe UI';
                font-size: 14px;
            }
            QGroupBox {
                border: 1px solid #cccccc;
                border-radius: 8px;
                margin-top: 15px;
                padding: 8px;
            }
            QGroupBox:title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 3px;
                font-weight: bold;
            }
            /* Default button style */
            QPushButton {
                background-color: #4CAF50;
                color: white;
                border: none;
                border-radius: 6px;
                padding: 8px 16px;
            }
            /* Hover state */
            QPushButton:hover {
                background-color: #45A049;
            }
            /* Pressed state */
            QPushButton:pressed {
                background-color: #388E3C;
                padding-left: 10px;  /* Slight shift for pressed effect */
                padding-top: 10px;
            }
            /* Emergency Stop button */
            QPushButton#emergency_stop {
                background-color: #e53935;
            }
            QPushButton#emergency_stop:hover {
                background-color: #d32f2f;
            }
            /* Toggle Sensor button */
            QPushButton#toggle_sensor {
                background-color: #ffb74d;
            }
            QPushButton#toggle_sensor:hover {
                background-color: #ffa726;
            }
            QProgressBar {
                text-align: center;
                border: 1px solid #888888;
                border-radius: 6px;
                padding: 2px;
            }
            QProgressBar::chunk {
                background-color: #4caf50;
                border-radius: 6px;
            }
        """)

        # Robot and motor placeholders
        self.robot = None
        self.motor = None

        # Color sensor state
        self.color_sensor_active = False

        # Helmet configuration
        self.current_helmet_size = None
        self.points = None

        # Cycle control variables
        self.cycle_thread = None
        self.stop_cycle_flag = False
        self.cycle_in_progress = False

        # Main stacked widget: Connection screen and Control screen
        self.stacked_widget = QStackedWidget()
        self.setCentralWidget(self.stacked_widget)

        # Create screens
        self.connection_screen = self.create_connection_screen()
        self.control_screen = self.create_control_screen()

        # Add screens to stack
        self.stacked_widget.addWidget(self.connection_screen)
        self.stacked_widget.addWidget(self.control_screen)

        # Timer for updating connection status every second
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self.update_status)
        self.status_timer.start(1000)

        # Connect progress signal
        self.update_progress.connect(self.update_cycle_progress)

    def create_connection_screen(self):
        """
        First screen: select robot IP, choose helmet size, connect.
        """
        screen = QWidget()
        layout = QVBoxLayout()
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(15)

        # Title label
        title = QLabel("TM12X Robot Connection")
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet("font-size: 28px; font-weight: bold;")
        layout.addWidget(title)

        # Robot Connection group
        ip_group = QGroupBox("Robot Connection")
        ip_layout = QVBoxLayout()
        ip_layout.setSpacing(10)

        self.ip_combo = QComboBox()
        self.ip_combo.addItems(["192.168.1.2", "127.0.0.1"])
        self.ip_combo.setEditable(True)
        ip_layout.addWidget(QLabel("Select Robot IP:"))
        ip_layout.addWidget(self.ip_combo)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.connect_to_robot)
        ip_layout.addWidget(self.connect_btn)

        ip_group.setLayout(ip_layout)
        layout.addWidget(ip_group)

        # Helmet Size group
        size_group = QGroupBox("Helmet Configuration")
        size_layout = QVBoxLayout()
        size_layout.setSpacing(10)

        self.size_combo = QComboBox()
        self.size_combo.addItems(["M", "XXL"])
        size_layout.addWidget(QLabel("Select Helmet Size:"))
        size_layout.addWidget(self.size_combo)

        size_group.setLayout(size_layout)
        layout.addWidget(size_group)

        # Connection status display
        self.connection_status = QLabel("Not connected")
        self.connection_status.setAlignment(Qt.AlignCenter)
        self.connection_status.setStyleSheet("background-color: lightgray; padding: 12px;")
        layout.addWidget(self.connection_status)

        # Continue button (initially disabled)
        self.continue_btn = QPushButton("CONTINUE →")
        self.continue_btn.setEnabled(False)
        self.continue_btn.setStyleSheet("""
            background-color: #ffeb3b;
            color: #000000;
            font-weight: bold;
        """)
        self.continue_btn.clicked.connect(self.go_to_control_screen)
        layout.addWidget(self.continue_btn)

        screen.setLayout(layout)
        return screen

    def create_control_screen(self):
        """
        Second screen: control panel with tabs for logs, cycle control,
        color sensor toggle, routine controls, and back button.
        """
        screen = QWidget()
        main_layout = QVBoxLayout()
        main_layout.setContentsMargins(20, 20, 20, 20)
        main_layout.setSpacing(15)

        # Title
        title = QLabel("TM12X Robot Control Panel")
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet("font-size: 28px; font-weight: bold;")
        main_layout.addWidget(title)

        # Tab widget for Operation Log / Color Sensor Log
        tabs = QTabWidget()
        tabs.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        # Operation Log tab
        log_tab = QWidget()
        log_layout = QVBoxLayout()
        log_layout.setContentsMargins(10, 10, 10, 10)
        log_layout.setSpacing(10)

        self.log_display = QTextEdit()
        self.log_display.setReadOnly(True)
        self.log_display.setStyleSheet("background-color: #E8F5E9;")  # light green
        log_layout.addWidget(self.log_display)

        # Emergency Stop button
        self.estop_btn = QPushButton("EMERGENCY STOP")
        self.estop_btn.setObjectName("emergency_stop")
        self.estop_btn.clicked.connect(self.emergency_stop)
        log_layout.addWidget(self.estop_btn)

        log_tab.setLayout(log_layout)
        tabs.addTab(log_tab, "Operation Log")

        # Color Sensor Log tab
        sensor_tab = QWidget()
        sensor_layout = QVBoxLayout()
        sensor_layout.setContentsMargins(10, 10, 10, 10)
        sensor_layout.setSpacing(10)

        self.sensor_log_display = QTextEdit()
        self.sensor_log_display.setReadOnly(True)
        self.sensor_log_display.setStyleSheet("background-color: #F1F8E9;")  # lighter green
        sensor_layout.addWidget(self.sensor_log_display)

        sensor_tab.setLayout(sensor_layout)
        tabs.addTab(sensor_tab, "Color Sensor Log")

        main_layout.addWidget(tabs)

        # Cycle Control group
        cycle_group = QGroupBox("Cycle Control")
        cycle_group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Minimum)
        cycle_layout = QVBoxLayout()
        cycle_layout.setSpacing(12)

        options_layout = QHBoxLayout()
        options_layout.setSpacing(10)
        self.cycle_check = QCheckBox("Run multiple cycles")
        self.cycle_spin = QSpinBox()
        self.cycle_spin.setRange(1, 100)
        self.cycle_spin.setValue(1)
        self.cycle_spin.setEnabled(False)
        self.cycle_check.stateChanged.connect(self.toggle_cycle_spin)

        options_layout.addWidget(self.cycle_check)
        options_layout.addWidget(QLabel("Number of cycles:"))
        options_layout.addWidget(self.cycle_spin)
        options_layout.addStretch()
        cycle_layout.addLayout(options_layout)

        self.complete_routine_btn = QPushButton("Run Complete Routine")
        self.complete_routine_btn.clicked.connect(self.run_complete_routine)
        cycle_layout.addWidget(self.complete_routine_btn)

        self.stop_cycle_btn = QPushButton("Stop Cycle")
        self.stop_cycle_btn.setStyleSheet("background-color: #ff9800;")
        self.stop_cycle_btn.clicked.connect(self.stop_cycle)
        self.stop_cycle_btn.setEnabled(False)
        cycle_layout.addWidget(self.stop_cycle_btn)

        self.progress_bar = QProgressBar()
        self.progress_bar.setFormat("%p%")
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        cycle_layout.addWidget(self.progress_bar)

        cycle_group.setLayout(cycle_layout)
        main_layout.addWidget(cycle_group)

        # Color Sensor Control group
        sensor_group = QGroupBox("Color Sensor Control")
        sensor_layout = QHBoxLayout()
        sensor_layout.setSpacing(15)

        self.sensor_btn = QPushButton("Toggle Color Sensor")
        self.sensor_btn.setObjectName("toggle_sensor")
        self.sensor_btn.clicked.connect(self.toggle_color_sensor)
        sensor_layout.addWidget(self.sensor_btn)

        self.sensor_led = QLabel()
        self.sensor_led.setFixedSize(20, 20)
        self.sensor_led.setStyleSheet("background-color: gray; border-radius: 10px;")
        sensor_layout.addWidget(self.sensor_led)
        sensor_layout.addStretch()

        sensor_group.setLayout(sensor_layout)
        main_layout.addWidget(sensor_group)

        # Routine Controls group
        routine_group = QGroupBox("Routine Controls")
        routine_layout = QVBoxLayout()
        routine_layout.setSpacing(12)

        routines = [
            ("Open Visor", self.open_visor),
            ("Open Chinguard", self.open_chinguard),
            ("Close Chinguard", self.close_chinguard),
            ("Close Visor", self.close_visor),
            ("Go Home", self.go_home)
        ]
        self.routine_btns = []
        self.routine_leds = []

        for name, handler in routines:
            row = QHBoxLayout()
            row.setSpacing(10)

            btn = QPushButton(name)
            btn.clicked.connect(handler)
            btn.setStyleSheet("background-color: #ffb74d;")  # light orange
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

            led = QLabel()
            led.setFixedSize(20, 20)
            led.setStyleSheet("background-color: gray; border-radius: 10px;")

            row.addWidget(btn)
            row.addWidget(led)
            routine_layout.addLayout(row)

            self.routine_btns.append(btn)
            self.routine_leds.append(led)

        routine_group.setLayout(routine_layout)
        main_layout.addWidget(routine_group)

        # Back to Connection button
        back_btn = QPushButton("← Back to Connection")
        back_btn.clicked.connect(self.go_to_connection_screen)
        back_btn.setStyleSheet("""
            background-color: #90a4ae;
            color: white;
        """)
        main_layout.addWidget(back_btn, alignment=Qt.AlignLeft)

        screen.setLayout(main_layout)
        return screen

    def toggle_cycle_spin(self, state):
        """
        Enable or disable the cycle count spin box based on the checkbox.
        """
        self.cycle_spin.setEnabled(state == Qt.Checked)

    def run_complete_routine(self):
        """
        Start the worker thread to execute the full open/close routine
        for the specified number of cycles.
        """
        if not self.robot or not self.motor or not self.points:
            self.log_display.append("Error: Robot not connected")
            return

        if self.cycle_in_progress:
            self.log_display.append("Cycle already in progress")
            return

        cycles = 1
        if self.cycle_check.isChecked():
            cycles = self.cycle_spin.value()

        # Disable controls during execution
        self.toggle_controls(False)
        self.stop_cycle_flag = False
        self.cycle_in_progress = True
        self.stop_cycle_btn.setEnabled(True)

        self.progress_bar.setValue(0)
        self.log_display.append(f"Starting complete routine for {cycles} cycle{'s' if cycles > 1 else ''}")

        self.cycle_thread = threading.Thread(
            target=self.execute_complete_routine,
            args=(cycles,)
        )
        self.cycle_thread.daemon = True
        self.cycle_thread.start()

    def execute_complete_routine(self, cycles):
        """
        Worker thread that runs:
        go_home → open_visor → open_chinguard → close_chinguard → close_visor
        for each cycle, emitting progress updates along the way.
        """
        try:
            for cycle in range(1, cycles + 1):
                if self.stop_cycle_flag:
                    self.update_progress.emit(cycle, cycles, "Cycle stopped by operator")
                    break

                self.update_progress.emit(cycle, cycles, f"Starting cycle {cycle}/{cycles}")

                try:
                    self.update_progress.emit(cycle, cycles, "Going home...")
                    self.robot.go_home(50)

                    self.update_progress.emit(cycle, cycles, "Opening visor...")
                    self.robot.open_visor(self.points, self.motor)

                    self.update_progress.emit(cycle, cycles, "Opening chinguard...")
                    self.robot.open_chinguard(self.points, self.motor)

                    self.update_progress.emit(cycle, cycles, "Closing chinguard...")
                    self.robot.close_chinguard(self.points, self.motor)

                    self.update_progress.emit(cycle, cycles, "Closing visor...")
                    self.robot.close_visor(self.points, self.motor)

                    progress = int(cycle / cycles * 100)
                    self.update_progress.emit(cycle, cycles, f"Completed cycle {cycle}/{cycles}")

                except Exception as e:
                    self.update_progress.emit(cycle, cycles, f"Error in cycle {cycle}: {str(e)}")
                    break

            if self.stop_cycle_flag:
                self.update_progress.emit(cycle, cycles, "Cycle sequence stopped")
            else:
                self.update_progress.emit(cycle, cycles, f"Completed all {cycles} cycles")

        except Exception as e:
            self.update_progress.emit(0, cycles, f"Critical error: {str(e)}")
        finally:
            self.cycle_in_progress = False
            self.update_progress.emit(cycles, cycles, "Ready")
            self.toggle_controls(True)
            self.stop_cycle_btn.setEnabled(False)

    def update_cycle_progress(self, current, total, message):
        """
        Slot connected to update_progress signal.
        Updates the progress bar and appends the message to Operation Log.
        """
        if total > 0:
            progress = int(current / total * 100)
            self.progress_bar.setValue(progress)

        self.log_display.append(message)
        self.log_display.verticalScrollBar().setValue(
            self.log_display.verticalScrollBar().maximum()
        )

    def stop_cycle(self):
        """
        Called when “Stop Cycle” button is clicked.
        Sets the stop flag and triggers emergency stop.
        """
        if self.cycle_in_progress:
            self.stop_cycle_flag = True
            self.log_display.append("Stopping cycle sequence...")
            self.emergency_stop()

    def toggle_controls(self, enabled):
        """
        Enable or disable major controls while a cycle is running.
        """
        self.complete_routine_btn.setEnabled(enabled)
        self.cycle_check.setEnabled(enabled)
        self.cycle_spin.setEnabled(enabled and self.cycle_check.isChecked())
        self.sensor_btn.setEnabled(enabled)
        for btn in self.routine_btns:
            btn.setEnabled(enabled)

    def connect_to_robot(self):
        """
        Attempt to connect to the TM12X robot at the specified IP,
        then initialize the Dynamixel motor.
        """
        ip = self.ip_combo.currentText().strip()
        self.connection_status.setText(f"Connecting to {ip}...")
        self.connection_status.setStyleSheet("background-color: yellow; padding: 12px;")
        QApplication.processEvents()  # Force UI update

        try:
            self.robot = TM12X(ip)
            # self.motor = DynamixelController(device_name="COM7", dxl_id=1)

            if not self.robot.connect_listen_node():
                raise RuntimeError("Failed to connect listen node")

            self.current_helmet_size = self.size_combo.currentText()
            self.points = self.robot.load_points(size=self.current_helmet_size)

            status_text = f"Connected to {ip}\nHelmet size: {self.current_helmet_size}"
            self.connection_status.setText(status_text)
            self.connection_status.setStyleSheet("background-color: lightgreen; padding: 12px;")
            self.continue_btn.setEnabled(True)

            log.info(f"Successfully connected to robot at {ip} with helmet size {self.current_helmet_size}")

        except Exception as e:
            error_msg = f"Connection failed: {str(e)}"
            self.connection_status.setText(error_msg)
            self.connection_status.setStyleSheet("background-color: pink; padding: 12px;")
            log.error(error_msg)

            if hasattr(self, 'robot') and self.robot:
                self.robot.close_connection()
            self.robot = None
            self.motor = None

    def go_to_control_screen(self):
        """
        Switch to the control screen once connection is successful.
        """
        self.stacked_widget.setCurrentIndex(1)
        self.log_display.append("=== Control Screen Activated ===")
        self.log_display.append(f"Robot: {self.ip_combo.currentText()}")
        self.log_display.append(f"Helmet Size: {self.current_helmet_size}")

    def go_to_connection_screen(self):
        """
        Switch back to the connection screen.
        """
        self.stacked_widget.setCurrentIndex(0)

    def update_status(self):
        """
        Called periodically to refresh the connection status on the connection screen.
        """
        if self.stacked_widget.currentIndex() == 0:
            if self.robot and hasattr(self.robot, 'modbus') and self.robot.modbus.is_socket_open():
                status_text = f"Connected to {self.ip_combo.currentText()}\nHelmet size: {self.current_helmet_size}"
                self.connection_status.setText(status_text)
                self.connection_status.setStyleSheet("background-color: lightgreen; padding: 12px;")
            else:
                self.connection_status.setText("Not connected")
                self.connection_status.setStyleSheet("background-color: lightgray; padding: 12px;")

    def emergency_stop(self):
        """
        Immediately stop all robot motion and halt any running cycle.
        """
        if self.robot:
            try:
                self.robot.stop()
                self.log_display.append("!!! EMERGENCY STOP ACTIVATED !!!")
                log.warning("Emergency stop activated")
                self.stop_cycle_flag = True
                if self.color_sensor_active:
                    self.toggle_color_sensor()
            except Exception as e:
                self.log_display.append(f"Emergency stop failed: {str(e)}")
                log.error(f"Emergency stop failed: {e}")
        else:
            self.log_display.append("No robot connected for emergency stop")

    def toggle_color_sensor(self):
        """
        Start or stop the color sensor detection loop.
        Logs sensor messages in the 'Color Sensor Log' tab.
        """
        if not self.color_sensor_active:
            try:
                self.sensor_thread = threading.Thread(target=self._sensor_worker)
                self.sensor_thread.daemon = True
                self.sensor_thread.start()
                self.color_sensor_active = True
                self.sensor_led.setStyleSheet("background-color: yellow; border-radius: 10px;")
                self.sensor_log_display.append("Color sensor activated")
                log.info("Color sensor activated")
            except Exception as e:
                self.sensor_log_display.append(f"Failed to start color sensor: {str(e)}")
                log.error(f"Color sensor start failed: {e}")
        else:
            try:
                stop_sensor()
                self.color_sensor_active = False
                self.sensor_led.setStyleSheet("background-color: gray; border-radius: 10px;")
                self.sensor_log_display.append("Color sensor deactivated")
                log.info("Color sensor deactivated")
            except Exception as e:
                self.sensor_log_display.append(f"Failed to stop color sensor: {str(e)}")
                log.error(f"Color sensor stop failed: {e}")

    def _sensor_worker(self):
        """
        Worker thread that calls run_detection_loop with a callback.
        Sensor messages are appended to the Color Sensor Log tab in real time.
        """
        try:
            run_detection_loop(callback=self._sensor_log_callback)
        except Exception as e:
            self.sensor_log_display.append(f"Sensor loop error: {str(e)}")

    def _sensor_log_callback(self, msg: str):
        """
        Callback invoked by run_detection_loop whenever a new message arrives.
        Appends msg to the Color Sensor Log text area.
        """
        self.sensor_log_display.append(msg)
        self.sensor_log_display.verticalScrollBar().setValue(
            self.sensor_log_display.verticalScrollBar().maximum()
        )

    def open_visor(self):
        # “Open Visor” 对应的 LED 是 index 0
        if not (self.robot and self.motor and self.points):
            return

        led = self.routine_leds[0]
        # 按钮点下后先把 LED 设为绿色
        led.setStyleSheet("background-color: green; border-radius: 10px;")
        QApplication.processEvents()  # 强制立刻重绘，让 LED 马上变绿

        try:
            self.log_display.append("Starting visor open routine...")
            self.robot.open_visor(self.points, self.motor)
            self.log_display.append("Visor open routine completed successfully")
            log.info("Visor open routine completed")
        except Exception as e:
            self.log_display.append(f"Visor open failed: {str(e)}")
            log.error(f"Visor open failed: {e}")
        finally:
            # 动作完毕（或出错）后恢复灰色
            led.setStyleSheet("background-color: gray; border-radius: 10px;")

    def open_chinguard(self):
        # “Open Chinguard” 对应的 LED 是 index 1
        if not (self.robot and self.motor and self.points):
            return

        led = self.routine_leds[1]
        led.setStyleSheet("background-color: green; border-radius: 10px;")
        QApplication.processEvents()

        try:
            self.log_display.append("Starting chinguard open routine...")
            self.robot.open_chinguard(self.points, self.motor)
            self.log_display.append("Chinguard open routine completed successfully")
            log.info("Chinguard open routine completed")
        except Exception as e:
            self.log_display.append(f"Chinguard open failed: {str(e)}")
            log.error(f"Chinguard open failed: {e}")
        finally:
            led.setStyleSheet("background-color: gray; border-radius: 10px;")

    def close_chinguard(self):
        # “Close Chinguard” 对应的 LED 是 index 2
        if not (self.robot and self.motor and self.points):
            return

        led = self.routine_leds[2]
        led.setStyleSheet("background-color: green; border-radius: 10px;")
        QApplication.processEvents()

        try:
            self.log_display.append("Starting chinguard close routine...")
            self.robot.close_chinguard(self.points, self.motor)
            self.log_display.append("Chinguard close routine completed successfully")
            log.info("Chinguard close routine completed")
        except Exception as e:
            self.log_display.append(f"Chinguard close failed: {str(e)}")
            log.error(f"Chinguard close failed: {e}")
        finally:
            led.setStyleSheet("background-color: gray; border-radius: 10px;")

    def close_visor(self):
        # “Close Visor” 对应的 LED 是 index 3
        if not (self.robot and self.motor and self.points):
            return

        led = self.routine_leds[3]
        led.setStyleSheet("background-color: green; border-radius: 10px;")
        QApplication.processEvents()

        try:
            self.log_display.append("Starting visor close routine...")
            self.robot.close_visor(self.points, self.motor)
            self.log_display.append("Visor close routine completed successfully")
            log.info("Visor close routine completed")
        except Exception as e:
            self.log_display.append(f"Visor close failed: {str(e)}")
            log.error(f"Visor close failed: {e}")
        finally:
            led.setStyleSheet("background-color: gray; border-radius: 10px;")

    def go_home(self):
        # “Go Home” 对应的 LED 是 index 4
        if not self.robot:
            return

        led = self.routine_leds[4]
        led.setStyleSheet("background-color: green; border-radius: 10px;")
        QApplication.processEvents()

        try:
            self.log_display.append("Returning to home position...")
            self.robot.go_home(50)
            self.log_display.append("Home position reached")
            log.info("Robot returned to home position")
        except Exception as e:
            self.log_display.append(f"Go home failed: {str(e)}")
            log.error(f"Go home failed: {e}")
        finally:
            led.setStyleSheet("background-color: gray; border-radius: 10px;")

    def closeEvent(self, event):
        """
        Override closeEvent to clean up resources:
        - Close robot connection
        - Stop color sensor if active
        - Stop any running cycle thread
        """
        if hasattr(self, 'robot') and self.robot:
            self.robot.close_connection()
        if hasattr(self, 'motor') and self.motor:
            self.motor.close()
        if hasattr(self, 'color_sensor_active') and self.color_sensor_active:
            stop_sensor()

        self.stop_cycle_flag = True
        if self.cycle_thread and self.cycle_thread.is_alive():
            self.cycle_thread.join(1.0)

        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    hmi = RobotHMI()
    hmi.show()
    sys.exit(app.exec_())
