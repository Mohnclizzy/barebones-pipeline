#!/usr/bin/env python3
"""
Shape Average Plotter

Subscribes to ODiSi data, calculates shapes, and plots the average shape
across multiple frames in real-time.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from odisi_msgs.msg import OdisiScan
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque

from odisi_driver.shape_model import strains_to_radius_mm, curvature_to_shape


class ShapeAveragePlotter(Node):
    def __init__(self):
        super().__init__('shape_average_plotter')

        # Parameters
        self.declare_parameter('window_mm', 80.0)
        self.declare_parameter('num_frames', 50)  # Number of frames to average

        self.window_mm = self.get_parameter('window_mm').value
        self.num_frames = self.get_parameter('num_frames').value

        self.get_logger().info(f"Window: {self.window_mm} mm | Averaging {self.num_frames} frames")

        # Storage for shapes
        self.shape_buffer = deque(maxlen=self.num_frames)
        self.positions_ref = None

        # QoS for ODiSi subscription
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscribe to ODiSi data
        self.sub = self.create_subscription(
            OdisiScan,
            '/odisi/scan',
            self._odisi_callback,
            qos
        )

        # Setup matplotlib
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(10, 8))
        self.line_avg, = self.ax.plot([], [], 'b-', linewidth=2, label='Average Shape')
        self.ax.set_xlabel('X Position (mm)')
        self.ax.set_ylabel('Y Position (mm)')
        self.ax.set_title(f'Shape Average ({self.num_frames} frames) - Window: {self.window_mm}mm')
        self.ax.grid(True, alpha=0.3)
        self.ax.legend()
        self.ax.set_aspect('equal')

        self.frame_count = 0

        self.get_logger().info("Shape average plotter ready!")

    def _odisi_callback(self, msg):
        try:
            positions = np.array(msg.positions_m, dtype=float)
            strain = np.array(msg.strain_microstrain, dtype=float)

            # Filter to window
            mask = positions >= (positions[-1] - self.window_mm / 1000.0)
            positions_tail = positions[mask]
            strain_tail = strain[mask]

            if len(positions_tail) < 10:
                return

            # Calculate radius and shape
            positions_array = np.array(positions_tail, dtype=float)
            strain_array = np.array(strain_tail, dtype=float)
            radius_mm = strains_to_radius_mm(strain_array)

            # Calculate shape (origin to tip)
            shape_xy = curvature_to_shape(radius_mm, strain_array, positions_array)

            # Convert to mm for plotting
            shape_xy_mm = shape_xy * 1000.0

            # Store reference positions (first frame)
            if self.positions_ref is None:
                self.positions_ref = positions_array

            # Add to buffer
            self.shape_buffer.append(shape_xy_mm)
            self.frame_count += 1

            # Calculate average
            if len(self.shape_buffer) > 0:
                shape_stack = np.array(self.shape_buffer)
                shape_avg = np.mean(shape_stack, axis=0)

                # Update plot
                self.line_avg.set_data(shape_avg[:, 0], shape_avg[:, 1])

                # Auto-scale
                self.ax.relim()
                self.ax.autoscale_view()

                # Update title with frame count
                self.ax.set_title(f'Shape Average ({len(self.shape_buffer)}/{self.num_frames} frames) - Frame #{self.frame_count}')

                self.fig.canvas.draw()
                self.fig.canvas.flush_events()

                if self.frame_count % 10 == 0:
                    self.get_logger().info(f"Frames: {self.frame_count} | Buffer: {len(self.shape_buffer)}/{self.num_frames}")

        except Exception as e:
            self.get_logger().error(f"Error in callback: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = ShapeAveragePlotter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        plt.close('all')


if __name__ == '__main__':
    main()
