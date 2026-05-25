#!/usr/bin/env python3
"""
Display strain values in terminal for the LAST 30 cm of fiber
Shows position and strain value at each gauge pitch
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from odisi_msgs.msg import OdisiScan
import numpy as np


class StrainDisplayLast30cm(Node):
    def __init__(self):
        super().__init__("strain_display_last30cm")

        # QoS: newest-only from DDS (matches the publisher)
        qos = QoSProfile(depth=1)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.subscription = self.create_subscription(
            OdisiScan,
            "/odisi/scan",
            self.scan_callback,
            qos
        )

        self.frame_count = 0
        print("\n" + "="*80)
        print("STRAIN VALUES - LAST 30 cm of Fiber")
        print("="*80)
        print("Waiting for data from /odisi/scan...\n")

    def scan_callback(self, msg: OdisiScan):
        self.frame_count += 1

        # Convert to numpy arrays
        positions = np.array(msg.positions_m)
        strains = np.array(msg.strain_microstrain)

        if len(positions) == 0 or len(strains) == 0:
            return

        # Filter for last 30 cm (0.3 m)
        max_pos = positions[-1]
        min_pos = max_pos - 0.30  # 30 cm = 0.30 m

        # Create mask for last 30 cm
        mask = positions >= min_pos
        pos_filtered = positions[mask]
        strain_filtered = strains[mask]

        if len(pos_filtered) == 0:
            return

        # Clear screen and display
        print("\033[2J\033[H")  # Clear screen and move cursor to top
        print("="*80)
        print(f"STRAIN VALUES - LAST 30 cm | Frame #{self.frame_count} | Channel: {msg.channel}")
        if msg.sensor_id:
            print(f"Sensor ID: {msg.sensor_id}")
        print(f"Fiber Range: {min_pos:.3f} m to {max_pos:.3f} m")
        print(f"Total Points in Last 30 cm: {len(pos_filtered)}")
        print("="*80)
        print(f"{'Position (m)':<15} {'Position (mm)':<15} {'Strain (µε)':<15}")
        print("-"*80)

        # Display each point
        for pos, strain in zip(pos_filtered, strain_filtered):
            pos_mm = pos * 1000  # Convert meters to millimeters
            print(f"{pos:>14.4f}  {pos_mm:>14.2f}  {strain:>14.2f}")

        print("-"*80)
        print(f"Min Strain: {strain_filtered.min():.2f} µε")
        print(f"Max Strain: {strain_filtered.max():.2f} µε")
        print(f"Avg Strain: {strain_filtered.mean():.2f} µε")
        print("="*80)
        print("\nPress Ctrl+C to exit")


def main(args=None):
    rclpy.init(args=args)
    node = StrainDisplayLast30cm()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\nShutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
