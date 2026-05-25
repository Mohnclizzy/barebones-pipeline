#!/usr/bin/env python3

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


class LivePlot(Node):
    def __init__(self, args):
        super().__init__("odisi_live_plot")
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
        y, y_label = self._select_y(m)
        if y.size == 0:
            self.get_logger().warn("No temperature data in message")
            return False

        pos = np.asarray(m.positions_m, float)

        # Fallback: if no positions are provided, plot by sample index
        if pos.size == 0:
            pos = np.arange(y.size, dtype=float)
            self.ax.set_xlabel("Sample index")
        elif pos.size != y.size:
            n = min(pos.size, y.size)
            pos, y = pos[:n], y[:n]

        # Clean + sort
        mask = np.isfinite(pos) & np.isfinite(y)
        if not mask.any():
            return False
        pos, y = pos[mask], y[mask]
        order = np.argsort(pos)
        pos, y = pos[order], y[order]

        # Decimate for speed if very dense
        if pos.size > self.args.max_points:
            step = max(1, pos.size // self.args.max_points)
            pos, y = pos[::step], y[::step]

        # Update line in-place
        self.line.set_data(pos, y)
        self.ax.set_ylabel(y_label)
        self.ax.set_title(f"Channel {m.channel}" + (f" — {m.sensor_id}" if m.sensor_id else ""))
        self.ax.relim()
        self.ax.autoscale_view()

        # Save PNG atomically
        tmp = self.args.out + ".tmp.png"
        self.fig.savefig(tmp, format="png", dpi=100)
        os.replace(tmp, self.args.out)
        return True


def main():
    ap = argparse.ArgumentParser(description="Live plot of /odisi/scan (newest-only)")
    ap.add_argument("--y", choices=["auto", "strain", "temp"], default="strain",
                    help="What to plot on Y axis")
    ap.add_argument("--rate-hz", type=float, default=8.0,
                    help="Plot refresh rate (PNG write rate)")
    ap.add_argument("--max-points", type=int, default=1500,
                    help="Max points drawn per frame (decimation)")
    ap.add_argument("--out", type=str, default="plots/live_strain.png",
                    help="Output PNG path")
    args = ap.parse_args()

    rclpy.init()
    node = LivePlot(args)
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
