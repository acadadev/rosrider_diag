#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rosrider_interfaces.msg import Diagnostics
import signal

import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

pg.setConfigOption('background', 'w')
pg.setConfigOption('foreground', 'k')

class PlotWindow(QtWidgets.QMainWindow):

    def __init__(self, node):

        super().__init__()

        self.setWindowTitle('ROSRider PID Tuner')

        self.node = node
        self.stop_requested = False
        signal.signal(signal.SIGINT, self.handle_sigint)

        # Plot Configuration
        self.x_max = 60 # 60 second sliding window

        # TODO: get param for pwm_scale,

        # Y Limits for PWM / RPM / Target
        self.pid_y_min = -16.0 # in radians
        self.pid_y_max = 16.0 # TODO:

        # Central Widget and Layout
        self.central_widget = QtWidgets.QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QtWidgets.QVBoxLayout()
        self.central_widget.setLayout(self.layout)

        # LINE STYLES/COLORS
        RPM_PEN = pg.mkPen('#00AA00', width=2, style=QtCore.Qt.PenStyle.SolidLine)
        TARGET_PEN = pg.mkPen('#AA0000', width=1, style=QtCore.Qt.PenStyle.SolidLine)
        PWM_PEN = pg.mkPen('#0000FF', width=2, style=QtCore.Qt.PenStyle.DotLine)
        CS_LEFT_PEN = pg.mkPen('#AAAA00', width=1)
        CS_RIGHT_PEN = pg.mkPen('#AA00AA', width=1)

        # LEFT Side Plot Widget (TOP) - RPM, TARGET, PWM
        self.left_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.left_plot_widget)

        self.left_plot_widget.setYRange(self.pid_y_min, self.pid_y_max, padding=0)
        self.left_plot_widget.disableAutoRange(axis='y')

        self.left_plot_widget.showGrid(x=True, y=True)
        self.left_plot_widget.disableAutoRange(axis='x')
        self.left_plot_widget.setTitle("Left Motor Driver (OMEGA, TARGET, PWM)")
        self.left_plot_widget.addLegend()

        self.line_left_rpm = self.left_plot_widget.plot(name='OMEGA', pen=RPM_PEN)
        self.line_left_target = self.left_plot_widget.plot(name='Target', pen=TARGET_PEN)
        self.line_left_pwm = self.left_plot_widget.plot(name='PWM', pen=PWM_PEN)

        # RIGHT Side Plot Widget (MIDDLE) - RPM, TARGET, PWM
        self.right_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.right_plot_widget)

        self.right_plot_widget.setYRange(self.pid_y_min, self.pid_y_max, padding=0)
        self.right_plot_widget.disableAutoRange(axis='y')

        self.right_plot_widget.showGrid(x=True, y=True)
        self.right_plot_widget.disableAutoRange(axis='x')
        self.right_plot_widget.setTitle("Right Motor Driver (OMEGA, TARGET, PWM)")
        self.right_plot_widget.addLegend()

        self.line_right_rpm = self.right_plot_widget.plot(name='OMEGA', pen=RPM_PEN)
        self.line_right_target = self.right_plot_widget.plot(name='Target', pen=TARGET_PEN)
        self.line_right_pwm = self.right_plot_widget.plot(name='PWM', pen=PWM_PEN)

        # CURRENT SENSE Plot Widget (BOTTOM) - CS Left & CS Right
        self.cs_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.cs_plot_widget)

        # AUTOSCALING ENABLED
        self.cs_plot_widget.enableAutoRange(axis='y')

        self.cs_plot_widget.showGrid(x=True, y=True)
        self.cs_plot_widget.disableAutoRange(axis='x')
        self.cs_plot_widget.setTitle("Current")
        self.cs_plot_widget.addLegend()

        self.line_cs_left = self.cs_plot_widget.plot(name='Current Left', pen=CS_LEFT_PEN)
        self.line_cs_right = self.cs_plot_widget.plot(name='Current Right', pen=CS_RIGHT_PEN)

        # Set Proportional Window Heights (5/12, 5/12, 2/12)
        self.layout.setStretch(0, 5) # Top (Left Diag)
        self.layout.setStretch(1, 5) # Middle (Right Diag)
        self.layout.setStretch(2, 2) # Bottom (CS Diag)

        # STATUS BAR SETUP
        self.status_bar = QtWidgets.QStatusBar()
        self.setStatusBar(self.status_bar)

        MONOSPACE_FONT = pg.QtGui.QFont("Monospace")
        self.status_labels = {}

        # HANDLE BUS VOLTAGE & CURRENT (Custom Combined Display)
        # Desired Format: BUS FF.FFV / FF.FFA

        # BUS Label (Only once)
        bus_label = QtWidgets.QLabel("BUS")
        bus_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignHCenter | QtCore.Qt.AlignmentFlag.AlignVCenter)
        bus_label.setFixedWidth(45) # Keep width consistent
        bus_label.setFont(MONOSPACE_FONT)
        self.status_bar.addWidget(bus_label)

        # Voltage Value (bus_voltage)
        voltage_label = QtWidgets.QLabel("{:.2f}V".format(0.0))
        voltage_label.setFixedWidth(70) # Keep width consistent
        voltage_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        voltage_label.setFont(MONOSPACE_FONT)
        self.status_bar.addWidget(voltage_label)
        self.status_labels["bus_voltage"] = (voltage_label, "{:.2f}V")

        # Separator (Between V and A)
        separator_label = QtWidgets.QLabel("/")
        separator_label.setFont(MONOSPACE_FONT)
        self.status_bar.addWidget(separator_label)

        # Current Value (bus_current)
        current_label = QtWidgets.QLabel("{:.2f}A".format(0.0))
        current_label.setFixedWidth(45) # Keep width consistent
        current_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        current_label.setFont(MONOSPACE_FONT)
        self.status_bar.addWidget(current_label)
        self.status_labels["bus_current"] = (current_label, "{:.2f}A")

        # Status field definitions: (Title, Node Attribute Name, Format String, Label Width, Value Width)
        status_fields = [
            # Status Codes
            ("PWR", "power_status", "0x{:02X}", 60, 40),
            ("MTR", "motor_status", "0x{:02X}", 60, 40),
            ("SYS", "system_status", "0x{:02X}", 60, 40),
            ("PACKET", "phase_error", "{:02d}", 75, 40)
        ]

        for title, key, fmt_str, label_width, value_width in status_fields:
            # Add Separator and Title Label (e.g., "| PWR")
            title_label = QtWidgets.QLabel(f"| {title}")
            title_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignHCenter | QtCore.Qt.AlignmentFlag.AlignVCenter)
            title_label.setFixedWidth(label_width)
            title_label.setFont(MONOSPACE_FONT)
            self.status_bar.addWidget(title_label)

            # Add Value Label
            if 'X' in fmt_str:
                initial_value = 0
            elif 'f' in fmt_str:
                initial_value = 0.0 # Should not happen with the current list, but safe to keep
            else:
                initial_value = 0

            value_label = QtWidgets.QLabel(fmt_str.format(initial_value))
            value_label.setFixedWidth(value_width)
            value_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
            value_label.setFont(MONOSPACE_FONT)

            self.status_bar.addWidget(value_label)
            self.status_labels[key] = (value_label, fmt_str)

        # Start the timer to update the plot periodically and spin ROS
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(50) # Update rate in ms (20 Hz)

    def handle_sigint(self, *args):
        self.stop_requested = True
        print("Shutdown requested (Ctrl+C received). Attempting clean exit...")

    def update_plot(self):
        if self.stop_requested:
            self.timer.stop()
            QtWidgets.QApplication.quit()
            return

        current_time_sec = self.node.get_current_time()

        if rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0)

        # Update Status Bar Values
        # Only update the status bar values after the first message has been received
        if self.node.last_msg_time > 0.0:
            # Clear the initial temporary message once data starts flowing (if it was ever set)
            self.status_bar.clearMessage()

            for key, (label, fmt_str) in self.status_labels.items():
                value = getattr(self.node, key)
                # Handle hex formatting for status codes
                if 'X' in fmt_str:
                     # For status codes, ensure they are treated as integers for hex formatting
                     label.setText(fmt_str.format(int(value)))
                else:
                     label.setText(fmt_str.format(value))

                if key == "power_status":
                    # Check if bit 7 (0x80) is set using bitwise AND
                    # We ensure value is treated as an integer for the bitwise operation
                    is_timeout = (int(value) & 0x80) != 0
                    if is_timeout:
                        # Set color to red if the critical bit is ON
                        label.setStyleSheet("color: red;")
                    else:
                        # Reset color to default (no stylesheet)
                        label.setStyleSheet("")
                # --- END OF NEW CODE ---

        # TODO: auto calculate 25.6 from max pwm
 
        # LEFT Side Plot Update (TOP Window)
        self.line_left_pwm.setData(self.node.times, self.node.left_pwm )
        self.line_left_rpm.setData(self.node.times, self.node.left_rpm )
        self.line_left_target.setData(self.node.times, self.node.left_target)

        # 2. RIGHT Side Plot Update (MIDDLE Window)
        self.line_right_pwm.setData(self.node.times, self.node.right_pwm )
        self.line_right_rpm.setData(self.node.times, self.node.right_rpm )
        self.line_right_target.setData(self.node.times, self.node.right_target)

        # 3. CURRENT SENSE Plot Update (BOTTOM Window)
        self.line_cs_left.setData(self.node.times, self.node.left_cs)
        self.line_cs_right.setData(self.node.times, self.node.right_cs)

        # Update X-axis range for ALL plots
        if self.node.times:
            current_time = self.node.times[-1]
            x_min_val = current_time - self.x_max
            x_max_val = current_time

            self.left_plot_widget.setXRange(x_min_val, x_max_val, padding=0)
            self.right_plot_widget.setXRange(x_min_val, x_max_val, padding=0)
            self.cs_plot_widget.setXRange(x_min_val, x_max_val, padding=0)


    def closeEvent(self, event):
        self.timer.stop()
        if rclpy.ok():
            self.node.destroy_node()
        event.accept()

class DiagnosticsPlotter(Node):

    def __init__(self):
        super().__init__('diagnostics_plotter_pyqt')

        # Data Storage (Plotting Data)
        self.times = []
        self.left_pwm = []
        self.left_rpm = []
        self.left_target = []
        self.left_cs = []
        self.right_pwm = []
        self.right_rpm = []
        self.right_target = []
        self.right_cs = []

        # Status Bar Data
        self.bus_voltage = 0.0
        self.bus_current = 0.0
        self.power_status = 0
        self.motor_status = 0
        self.system_status = 0
        self.phase_error = 0
        self.last_msg_time = 0.0
        self.prev_msg_time = 0.0

        self.x_max = 60
        self.start_time = self.get_clock().now().nanoseconds / 1e9

        self.create_subscription(Diagnostics, '/rosrider/diagnostics', self.diagnostics_callback, 10)

    def get_current_time(self):
        return self.get_clock().now().nanoseconds / 1e9 - self.start_time

    def diagnostics_callback(self, msg):
        current_time = self.get_current_time()

        # Plotting Data
        self.times.append(current_time)

        self.left_pwm.append(float(msg.pwm_left) / 25.6)
        self.left_rpm.append(msg.omega_left) # TODO : omega auto
        self.left_target.append(msg.target_left)
        self.left_cs.append(msg.cs_left)

        self.right_pwm.append(float(msg.pwm_right) / 25.6)
        self.right_rpm.append(msg.omega_right) # TODO
        self.right_target.append(msg.target_right)
        self.right_cs.append(msg.cs_right)

        # Status Bar Data
        self.bus_voltage = float(msg.bus_voltage)
        self.bus_current = float(msg.bus_current)
        self.power_status = int(msg.power_status)
        self.motor_status = int(msg.motor_status)
        self.system_status = int(msg.system_status)
        self.phase_error = int(msg.phase_error)

        # Update timing information
        self.prev_msg_time = self.last_msg_time
        self.last_msg_time = current_time

        self.trim_data(current_time)

    def trim_data(self, current_time):
        cutoff_time = current_time - self.x_max
        while self.times and self.times[0] < cutoff_time:
            self.times.pop(0)
            self.left_pwm.pop(0)
            self.left_rpm.pop(0)
            self.left_target.pop(0)
            self.left_cs.pop(0)
            self.right_pwm.pop(0)
            self.right_rpm.pop(0)
            self.right_target.pop(0)
            self.right_cs.pop(0)


def main(args=None):

    rclpy.init(args=args)
    node = DiagnosticsPlotter()

    app = pg.mkQApp("ROSRider PID Tuner")
    win = PlotWindow(node)
    win.resize(1920, 1080)
    #win.showFullScreen()

    win.show()

    try:
        app.exec()
    except Exception as e:
        print(f"Application error during execution: {e}")
    finally:
        if rclpy.ok():
             rclpy.shutdown()

if __name__ == '__main__':
    main()
