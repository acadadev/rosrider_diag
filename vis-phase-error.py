#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rosrider_interfaces.msg import Diagnostics
import signal
import sys

import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

# Set white background for better visibility
pg.setConfigOption('background', 'w')
pg.setConfigOption('foreground', 'k')

class PlotWindow(QtWidgets.QMainWindow):

    def __init__(self, node):
        super().__init__()

        self.setWindowTitle('Phase Error Visualizer')
        self.node = node
        self.stop_requested = False
        signal.signal(signal.SIGINT, self.handle_sigint)

        # Plot Configuration
        self.x_max = 60 # Keep 60 second sliding window for X axis

        # Central Widget and Layout
        self.central_widget = QtWidgets.QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QtWidgets.QVBoxLayout()
        self.central_widget.setLayout(self.layout)

        # Line Style
        AGE_PEN = pg.mkPen('#0000FF', width=2)

        self.plot_widget = pg.PlotWidget()
        self.layout.addWidget(self.plot_widget)

        # STATIC Y RANGE
        self.plot_widget.setYRange(-1024, 1024, padding=0)
        self.plot_widget.disableAutoRange(axis='y')

        self.plot_widget.showGrid(x=True, y=True)
        self.plot_widget.setTitle("Phase Error")
        self.plot_widget.setLabel('left', 'Age', units='')
        self.plot_widget.setLabel('bottom', 'Time', units='s')
        
        self.line_phase_error = self.plot_widget.plot(name='Phase Error', pen=AGE_PEN)

        # Start the timer to update the plot
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(50) # 20 Hz update

    def handle_sigint(self, *args):
        self.stop_requested = True
        print("Shutdown requested...")

    def update_plot(self):
        if self.stop_requested:
            self.timer.stop()
            QtWidgets.QApplication.quit()
            return

        # Spin ROS to get new messages
        if rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0)

        # Update Plot Data
        self.line_phase_error.setData(self.node.times, self.node.phase_error)

        # Update X-axis (Sliding Window)
        if self.node.times:
            current_time = self.node.times[-1]
            x_min_val = current_time - self.x_max
            x_max_val = current_time
            self.plot_widget.setXRange(x_min_val, x_max_val, padding=0)

    def closeEvent(self, event):
        self.timer.stop()
        if rclpy.ok():
            self.node.destroy_node()
        event.accept()


class DiagnosticsSubscriber(Node):

    def __init__(self):
        super().__init__('phase_error_plotter')

        self.times = []
        self.phase_error = []

        self.x_max = 60
        self.start_time = self.get_clock().now().nanoseconds / 1e9

        self.create_subscription(Diagnostics, '/rosrider/diagnostics', self.diagnostics_callback, 10)

    def get_current_time(self):
        return self.get_clock().now().nanoseconds / 1e9 - self.start_time

    def diagnostics_callback(self, msg):
        current_time = self.get_current_time()

        self.times.append(current_time)
        self.phase_error.append(msg.phase_error)

        self.trim_data(current_time)

    def trim_data(self, current_time):
        # Remove data older than x_max seconds
        cutoff_time = current_time - self.x_max
        while self.times and self.times[0] < cutoff_time:
            self.times.pop(0)
            self.phase_error.pop(0)


def main(args=None):
    rclpy.init(args=args)
    node = DiagnosticsSubscriber()

    app = pg.mkQApp("Phase Error Visualizer")
    win = PlotWindow(node)
    win.resize(800, 600)
    win.show()

    try:
        app.exec()
    except Exception as e:
        print(f"Error: {e}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
