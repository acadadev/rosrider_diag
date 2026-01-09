#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rosrider_interfaces.msg import Diagnostics
import signal

import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

class PlotWindow(QtWidgets.QMainWindow):

    def __init__(self, node):

        super().__init__()

        self.setWindowTitle('ROSRider PWM Visualizer')

        self.node = node
        self.stop_requested = False
        signal.signal(signal.SIGINT, self.handle_sigint)

        # Plot Configuration
        self.x_max = 60 # 60 second sliding window

        # Y Limits for PWM (Set to +/- 1024 as requested for PWM range)
        self.pid_y_min = -512.0
        self.pid_y_max = 512.0

        # Central Widget and Layout
        self.central_widget = QtWidgets.QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QtWidgets.QVBoxLayout()
        self.central_widget.setLayout(self.layout)

        # LINE STYLES/COLORS
        # RPM and TARGET pens removed as they are no longer plotted in the top two windows
        PWM_PEN = pg.mkPen('#00FFFF', width=1)
        CS_LEFT_PEN = pg.mkPen('#AAAA00', width=1)
        CS_RIGHT_PEN = pg.mkPen('#AA00AA', width=1)

        # LEFT Side Plot Widget (TOP) - PWM Only (Left Motor)
        self.left_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.left_plot_widget)

        # Apply the new +/- 1024 scale
        self.left_plot_widget.setYRange(self.pid_y_min, self.pid_y_max, padding=0)
        self.left_plot_widget.disableAutoRange(axis='y')

        self.left_plot_widget.showGrid(x=True, y=True)
        self.left_plot_widget.disableAutoRange(axis='x')
        self.left_plot_widget.setTitle("Left Motor PWM Output (-1024 to 1024)") # Updated title
        self.left_plot_widget.addLegend()

        # Only plot PWM
        # self.line_left_rpm = self.left_plot_widget.plot(name='RPM', pen=RPM_PEN) # Removed
        # self.line_left_target = self.left_plot_widget.plot(name='Target', pen=TARGET_PEN) # Removed
        self.line_left_pwm = self.left_plot_widget.plot(name='PWM', pen=PWM_PEN)

        # RIGHT Side Plot Widget (MIDDLE) - PWM Only (Right Motor)
        self.right_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.right_plot_widget)

        # Apply the new +/- 1024 scale
        self.right_plot_widget.setYRange(self.pid_y_min, self.pid_y_max, padding=0)
        self.right_plot_widget.disableAutoRange(axis='y')

        self.right_plot_widget.showGrid(x=True, y=True)
        self.right_plot_widget.disableAutoRange(axis='x')
        self.right_plot_widget.setTitle("Right Motor PWM Output (-1024 to 1024)") # Updated title
        self.right_plot_widget.addLegend()

        # Only plot PWM
        # self.line_right_rpm = self.right_plot_widget.plot(name='RPM', pen=RPM_PEN) # Removed
        # self.line_right_target = self.right_plot_widget.plot(name='Target', pen=TARGET_PEN) # Removed
        self.line_right_pwm = self.right_plot_widget.plot(name='PWM', pen=PWM_PEN)

        # CURRENT SENSE Plot Widget (BOTTOM) - CS Left & CS Right (Unchanged)
        self.cs_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.cs_plot_widget)

        # AUTOSCALING ENABLED for current sense
        self.cs_plot_widget.enableAutoRange(axis='y')

        self.cs_plot_widget.showGrid(x=True, y=True)
        self.cs_plot_widget.disableAutoRange(axis='x')
        self.cs_plot_widget.setTitle("Current Sense")
        self.cs_plot_widget.addLegend()

        self.line_cs_left = self.cs_plot_widget.plot(name='Current Sense Left', pen=CS_LEFT_PEN)
        self.line_cs_right = self.cs_plot_widget.plot(name='Current Sense Right', pen=CS_RIGHT_PEN)

        # Set Proportional Window Heights (5/12, 5/12, 2/12)
        self.layout.setStretch(0, 5) # Top (Left PWM)
        self.layout.setStretch(1, 5) # Middle (Right PWM)
        self.layout.setStretch(2, 2) # Bottom (CS Diag)

        # STATUS BAR SETUP (Unchanged)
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
            ("PACKET", "packet_age", "{:02d}", 75, 40)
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

        # Update Status Bar Values (Unchanged)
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

        # LEFT Side Plot Update (TOP Window) - Now only showing PWM
        self.line_left_pwm.setData(self.node.times, self.node.left_pwm)
        # self.line_left_rpm.setData(self.node.times, self.node.left_rpm) # Removed
        # self.line_left_target.setData(self.node.times, self.node.left_target) # Removed

        # 2. RIGHT Side Plot Update (MIDDLE Window) - Now only showing PWM
        self.line_right_pwm.setData(self.node.times, self.node.right_pwm)
        # self.line_right_rpm.setData(self.node.times, self.node.right_rpm) # Removed
        # self.line_right_target.setData(self.node.times, self.node.right_target) # Removed

        # 3. CURRENT SENSE Plot Update (BOTTOM Window) (Unchanged)
        self.line_cs_left.setData(self.node.times, self.node.left_cs)
        self.line_cs_right.setData(self.node.times, self.node.right_cs)

        # Update X-axis range for ALL plots (Unchanged)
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

        # Data Storage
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
        self.packet_age = 0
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
        self.left_pwm.append(float(msg.pwm_left))
        self.left_rpm.append(msg.rpm_left)
        self.left_target.append(msg.target_left)
        self.left_cs.append(msg.cs_left) 

        self.right_pwm.append(float(msg.pwm_right))
        self.right_rpm.append(msg.rpm_right)
        self.right_target.append(msg.target_right) 
        self.right_cs.append(msg.cs_right)

        # Status Bar Data
        self.bus_voltage = float(msg.bus_voltage)
        self.bus_current = float(msg.bus_current)
        self.power_status = int(msg.power_status)
        self.motor_status = int(msg.motor_status)
        self.system_status = int(msg.system_status)
        self.packet_age = int(msg.packet_age)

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

    app = pg.mkQApp("ROSRider PWM Visualizer")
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
