#!/usr/bin/env python3
"""
Live Radius of Curvature Viewer

- Subscribes to /odisi/scan (odisi_msgs/OdisiScan)
- Calculates radius of curvature from strain using your equation
- Displays real-time statistics in terminal
"""

import numpy as np
from datetime import datetime
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from odisi_msgs.msg import OdisiScan

try:
    from .shape_model import strains_to_radius_mm
except ImportError:
    from shape_model import strains_to_radius_mm


class LiveRadiusViewer(Node):

    def __init__(self):
        super().__init__("live_radius_viewer")

        # ---------------- PARAMETERS ----------------
        self.declare_parameter("window_mm", 10.0)  # Change this value (in mm)
        self.window_m = self.get_parameter("window_mm").value / 1000.0

        # ---------------- ROS SUB ----------------
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.sub = self.create_subscription(
            OdisiScan,
            "/odisi/scan",
            self.scan_callback,
            qos
        )

        self.frame_count = 0

        self.get_logger().info("=" * 70)
        self.get_logger().info("LIVE RADIUS OF CURVATURE VIEWER")
        self.get_logger().info(f"Window size: {self.window_m*1000:.1f} mm from tip")
        self.get_logger().info("=" * 70)


    def scan_callback(self, msg: OdisiScan):
        try:
            positions = list(msg.positions_m)
            strain = list(msg.strain_microstrain)

            if not positions or not strain:
                return

            # ---------------- LAST 60 mm ----------------
            tip_position = positions[-1]
            threshold = tip_position - self.window_m

            positions_tail = []
            strain_tail = []

            for p, s in zip(positions, strain):
                if p >= threshold:
                    positions_tail.append(p)
                    strain_tail.append(s)

            if not positions_tail:
                return

            # ---------------- CALCULATE RADIUS OF CURVATURE ----------------
            strain_array = np.array(strain_tail, dtype=float)
            radius_mm = strains_to_radius_mm(strain_array)

            # ---------------- LIVE DISPLAY ----------------
            # Filter valid (finite) radius values
            radius_valid = radius_mm[np.isfinite(radius_mm)]

            if len(radius_valid) > 0:
                radius_min = np.min(radius_valid)

                # Print minimum radius only
                print(f"\r[Frame {self.frame_count:4d}] Min Radius: {radius_min:7.2f} mm",
                      end='', flush=True)

                # Print detailed info every 50 frames
                if self.frame_count % 50 == 0 and self.frame_count > 0:
                    print()  # New line
                    self.get_logger().info(f"Frame {self.frame_count}: Min Radius = {radius_min:.2f} mm")
            else:
                print(f"\r[Frame {self.frame_count:4d}] No valid radius data",
                      end='', flush=True)

            self.frame_count += 1

        except Exception as e:
            self.get_logger().error(f"Error in callback: {e}")


def main():
    rclpy.init()
    node = LiveRadiusViewer()

    try:
        print("\n" + "=" * 70)
        print("LIVE RADIUS OF CURVATURE DISPLAY")
        print("Press Ctrl+C to stop")
        print("=" * 70 + "\n")
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\n" + "=" * 70)
        print(f"Stopped after {node.frame_count} frames")
        print("=" * 70)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
