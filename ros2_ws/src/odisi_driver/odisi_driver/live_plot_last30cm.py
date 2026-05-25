#!/usr/bin/env python3
"""
Live plot showing only the LAST 30 cm of the fiber
"""

import os, argparse, threading
import numpy as np

import matplotlib
matplotlib.use("Agg")  # headless in container
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import MultiThreadedExecutor
from odisi_msgs.msg import OdisiScan


class LivePlotLast30cm(Node):
    def __init__(self, args):
        super().__init__("odisi_live_plot_last30cm")
        self.args = args

        # QoS: newest-only from DDS
        qos = QoSProfile(depth=1)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(OdisiScan, "/odisi/scan", self._cb, qos)

        # Shared state
        self._lock = threading.Lock()
        self._latest = None  # type: OdisiScan | None
        self._last_ns = -1

        # Plot skeleton (reuse line for speed)
        self.fig, self.ax = plt.subplots(figsize=(8, 4.5), dpi=100)
        (self.line,) = self.ax.plot([], [], linewidth=1)
        self.ax.set_xlabel("Position (m)")
        self.ax.set_ylabel("Value")
        self.ax.set_title("Last 30 cm of Fiber")
        self.ax.grid(True)
        os.makedirs(os.path.dirname(self.args.out), exist_ok=True)

        # Timer: draw at steady refresh
        period = 1.0 / max(1.0, self.args.rate_hz)
        self.create_timer(period, self._tick)

    # ---------- ROS callbacks ----------

    def _cb(self, m: OdisiScan):
        # Always keep only the newest message
        with self._lock:
            self._latest = m

    def _tick(self):
        with self._lock:
            m = self._latest
        if not m:
            return

        ns = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if ns <= self._last_ns:
            return

        if self._plot_once(m):
            self._last_ns = ns

    # ---------- plotting ----------

    def _select_y(self, m: OdisiScan):
        # Decide what to plot on Y
        if self.args.y == "strain" and m.strain_microstrain:
            return np.asarray(m.strain_microstrain, float), "Strain (µε)"
        if self.args.y == "temp" and m.temperature_c:
            return np.asarray(m.temperature_c, float), "Temperature (°C)"
        # auto
        if m.strain_microstrain:
            return np.asarray(m.strain_microstrain, float), "Strain (µε)"
        return np.asarray(m.temperature_c, float), "Temperature (°C)"

    def _plot_once(self, m: OdisiScan) -> bool:
        pos = np.asarray(m.positions_m, float)
        y, y_label = self._select_y(m)
        if pos.size == 0 or y.size == 0:
            return False

        # Clean + sort
        mask = np.isfinite(pos) & np.isfinite(y)
        if not mask.any():
            return False
        pos, y = pos[mask], y[mask]
        order = np.argsort(pos)
        pos, y = pos[order], y[order]

        # Filter to only show LAST 30 cm (0.3 m)
        max_pos = pos[-1]  # Maximum position (end of fiber)
        min_pos = max_pos - 0.3  # 30 cm before the end

        # Create mask for last 30 cm
        mask_30cm = pos >= min_pos
        pos_filtered = pos[mask_30cm]
        y_filtered = y[mask_30cm]

        if pos_filtered.size == 0:
            return False

        # Decimate for speed if very dense
        if pos_filtered.size > self.args.max_points:
            step = max(1, pos_filtered.size // self.args.max_points)
            pos_filtered, y_filtered = pos_filtered[::step], y_filtered[::step]

        # Update line in-place
        self.line.set_data(pos_filtered, y_filtered)
        self.ax.set_ylabel(y_label)
        self.ax.set_title(f"Last 30 cm — Channel {m.channel}" + (f" — {m.sensor_id}" if m.sensor_id else ""))

        # Set x-axis limits to show only last 30 cm
        self.ax.set_xlim(min_pos, max_pos)

        # Auto-scale Y axis
        self.ax.relim()
        self.ax.autoscale_view(scalex=False, scaley=True)

        # Save PNG atomically
        tmp = self.args.out + ".tmp.png"
        self.fig.savefig(tmp, format="png", dpi=100)
        os.replace(tmp, self.args.out)
        return True


def main():
    ap = argparse.ArgumentParser(description="Live plot of LAST 30 cm from /odisi/scan")
    ap.add_argument("--y", choices=["auto", "strain", "temp"], default="strain",
                    help="What to plot on Y axis")
    ap.add_argument("--rate-hz", type=float, default=8.0,
                    help="Plot refresh rate (PNG write rate)")
    ap.add_argument("--max-points", type=int, default=1500,
                    help="Max points drawn per frame (decimation)")
    ap.add_argument("--out", type=str, default="plots/live_strain_last30cm.png",
                    help="Output PNG path")
    args = ap.parse_args()

    rclpy.init()
    node = LivePlotLast30cm(args)
    try:
        # Two threads so sub callback isn't blocked by PNG writes
        exec = MultiThreadedExecutor(num_threads=2)
        exec.add_node(node)
        exec.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
