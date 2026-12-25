#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data  # Added for Gazebo QoS compatibility
from rclpy.parameter import Parameter          # Added for simulation time override
import signal

import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

class PlotWindow(QtWidgets.QMainWindow):

    def __init__(self, node):

        super().__init__()
        self.setWindowTitle('/cmd_vel vs /odom')

        self.node = node
        self.stop_requested = False # Flag for controlled shutdown (used by Ctrl+C handler)

        # Set up signal handler for Ctrl+C (SIGINT)
        signal.signal(signal.SIGINT, self.handle_sigint)

        # Plot Configuration
        self.x_max = 60 # 60 second sliding window

        # Fixed Y Limits as requested (Autoscaling is disabled)
        self.linear_y_min = -0.5
        self.linear_y_max = 0.5
        self.angular_y_min = -2.0
        self.angular_y_max = 2.0

        # Central Widget and Layout
        self.central_widget = QtWidgets.QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QtWidgets.QVBoxLayout()
        self.central_widget.setLayout(self.layout)

        # Linear X Plot Widget (TOP)
        self.linear_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.linear_plot_widget)

        # Set fixed Y range and disable all autoscaling on Y-axis
        self.linear_plot_widget.setYRange(self.linear_y_min, self.linear_y_max, padding=0)
        self.linear_plot_widget.disableAutoRange(axis='y')

        self.linear_plot_widget.showGrid(x=True, y=True)
        self.linear_plot_widget.disableAutoRange(axis='x') # Keep X fixed to the 60s window
        self.linear_plot_widget.setTitle("linear x velocity")

        # Create Plot Data Items for linear x
        self.line_cmd_lin = self.linear_plot_widget.plot(pen=pg.mkPen('#00AA00', width=1, style=QtCore.Qt.PenStyle.DotLine))
        self.line_odom_lin = self.linear_plot_widget.plot(pen=pg.mkPen('#AA0000', width=1))

        # Angular Z Plot Widget (BOTTOM)
        self.angular_plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.angular_plot_widget)

        # Set fixed Y range and disable all autoscaling on Y-axis
        self.angular_plot_widget.setYRange(self.angular_y_min, self.angular_y_max, padding=0)
        self.angular_plot_widget.disableAutoRange(axis='y')

        self.angular_plot_widget.showGrid(x=True, y=True)
        self.angular_plot_widget.disableAutoRange(axis='x') # Keep X fixed to the 60s window
        self.angular_plot_widget.setTitle("angular z velocity")

        # Create Plot Data Items for angular z
        self.line_cmd_ang = self.angular_plot_widget.plot(pen=pg.mkPen('#00AA00', width=1, style=QtCore.Qt.PenStyle.DotLine))
        self.line_odom_ang = self.angular_plot_widget.plot(pen=pg.mkPen('#0000AA', width=1))

        # Start the timer to update the plot periodically and spin ROS
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(50) # Update rate in ms (20 Hz)

    def handle_sigint(self, *args):
        """Handle SIGINT (Ctrl+C) by setting the shutdown flag."""
        self.stop_requested = True
        print("Shutdown requested (Ctrl+C received). Attempting clean exit...")

    def update_plot(self):
        # 0. Check for shutdown request first
        if self.stop_requested:
            # Safely stop the timer and close the application
            self.timer.stop()
            QtWidgets.QApplication.quit()
            return

        # Process any pending ROS messages (essential for getting new data)
        # Check rclpy.ok() to prevent calling spin_once on a defunct context
        if rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0)

        # Linear X Plot Update
        self.line_cmd_lin.setData(self.node.times, self.node.cmd_linear_x)
        self.line_odom_lin.setData(self.node.times, self.node.odom_linear_x)

        # Angular Z Plot Update
        self.line_cmd_ang.setData(self.node.times, self.node.cmd_angular_z)
        self.line_odom_ang.setData(self.node.times, self.node.odom_angular_z)

        # Update X-axis range to show the sliding window for BOTH plots
        if self.node.times:
            current_time = self.node.times[-1]
            x_min_val = current_time - self.x_max
            x_max_val = current_time

            self.linear_plot_widget.setXRange(x_min_val, x_max_val, padding=0)
            self.angular_plot_widget.setXRange(x_min_val, x_max_val, padding=0)

    def closeEvent(self, event):
        """
        Override the close event to ensure the Qt timer and ROS node are shut down.
        """
        self.timer.stop()
        if rclpy.ok():
            self.node.destroy_node()
        event.accept()

# ROS Node - Data Collector
class OdomCmdVelPlotter(Node):
    """
    ROS node that subscribes to /cmd_vel and /odom and stores the data.
    """
    def __init__(self):
        # Force the node to use simulation time internally
        super().__init__(
            'odom_cmd_vel_plotter_pyqt',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True) 
            ]
        )

        # Data Storage
        self.times = []
        self.cmd_linear_x = []
        self.cmd_angular_z = []
        self.odom_linear_x = []
        self.odom_angular_z = []

        self.x_max = 90
        self.start_time = self.get_clock().now().nanoseconds / 1e9

        # Subscriptions
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # Use qos_profile_sensor_data for Gazebo compatibility
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)

    def get_current_time(self):
        return self.get_clock().now().nanoseconds / 1e9 - self.start_time

    def cmd_vel_callback(self, msg: Twist):
        current_time = self.get_current_time()

        # Synchronize arrays to prevent pyqtgraph rendering failures
        if not self.times or current_time > self.times[-1]:
            # Time advanced: Add a new synced data point to ALL lists
            self.times.append(current_time)
            self.odom_linear_x.append(self.odom_linear_x[-1] if self.odom_linear_x else 0.0)
            self.odom_angular_z.append(self.odom_angular_z[-1] if self.odom_angular_z else 0.0)
            self.cmd_linear_x.append(msg.linear.x)
            self.cmd_angular_z.append(msg.angular.z)
        else:
            # Same timestamp tick: Just update the most recent value
            self.cmd_linear_x[-1] = msg.linear.x
            self.cmd_angular_z[-1] = msg.angular.z

        self.trim_data(current_time)

    def odom_callback(self, msg: Odometry):
        current_time = self.get_current_time()

        # Synchronize arrays to prevent pyqtgraph rendering failures
        if not self.times or current_time > self.times[-1]:
            # Time advanced: Add a new synced data point to ALL lists
            self.times.append(current_time)
            self.cmd_linear_x.append(self.cmd_linear_x[-1] if self.cmd_linear_x else 0.0)
            self.cmd_angular_z.append(self.cmd_angular_z[-1] if self.cmd_angular_z else 0.0)
            self.odom_linear_x.append(msg.twist.twist.linear.x)
            self.odom_angular_z.append(msg.twist.twist.angular.z)
        else:
            # Same timestamp tick: Just update the most recent value
            self.odom_linear_x[-1] = msg.twist.twist.linear.x
            self.odom_angular_z[-1] = msg.twist.twist.angular.z

        self.trim_data(current_time)

    def trim_data(self, current_time):
        while self.times and self.times[0] < current_time - self.x_max:
            self.times.pop(0)
            self.cmd_linear_x.pop(0)
            self.cmd_angular_z.pop(0)
            self.odom_linear_x.pop(0)
            self.odom_angular_z.pop(0)


def main(args=None):

    rclpy.init(args=args)
    node = OdomCmdVelPlotter()

    app = pg.mkQApp("/cmd_vel vs /odom")

    win = PlotWindow(node)
    win.resize(1200, 800)
    # win.showFullScreen()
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
