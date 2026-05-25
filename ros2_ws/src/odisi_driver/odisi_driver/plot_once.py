from __future__ import annotations

import argparse
import os
import math
import time

import rclpy
from rclpy.node import Node
from odisi_msgs.msg import OdisiScan

# Use non-interactive backend for containers
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


class _Collector(Node):
    def __init__(self, topic: str, n_frames: int):
        super().__init__("odisi_plot_once")
        self._topic = topic
        self._target = max(1, int(n_frames))
        self._frames = []
        self._sub = self.create_subscription(OdisiScan, topic, self._cb, 10)

    @property
    def frames(self):
        return self._frames

    def _cb(self, m: OdisiScan):
        # Choose y array (strain or temperature)
        if m.strain_microstrain:
            y = list(m.strain_microstrain)
            y_label = "Strain (µε)"
        elif m.temperature_c:
            y = list(m.temperature_c)
            y_label = "Temperature (°C)"
        else:
            # Nothing to plot in this frame, skip
            return

        pos = list(m.positions_m)
        # Basic sanity: keep only finite pairs
        cleaned_pos = []
        cleaned_y = []
        for px, py in zip(pos, y):
            if isinstance(px, float) and isinstance(py, float):
                if math.isfinite(px) and math.isfinite(py):
                    cleaned_pos.append(px)
                    cleaned_y.append(py)

        # Sort by position so the line is continuous
        order = sorted(range(len(cleaned_pos)), key=lambda i: cleaned_pos[i])
        pos_sorted = [cleaned_pos[i] for i in order]
        y_sorted = [cleaned_y[i] for i in order]

        self._frames.append((m, pos_sorted, y_sorted, y_label))
        if len(self._frames) >= self._target:
            rclpy.shutdown()


def _plot(frames, out_path: str):
    """
    Plot one frame (or mean of N frames if multiple were collected) to out_path.
    """
    if not frames:
        raise RuntimeError("No frames collected to plot.")

    # If multiple frames, elementwise-average y assuming identical layout
    # (ODiSI metadata/layout should be constant while measuring).
    first_msg, pos0, y0, label = frames[0]
    if len(frames) == 1:
        pos, y = pos0, y0
        title = f"Channel {first_msg.channel} — {first_msg.sensor_id}"
    else:
        # Ensure all frames have same length; if not, trim to min length
        min_len = min(len(y0), *(len(f[2]) for f in frames))
        pos = pos0[:min_len]
        acc = [0.0] * min_len
        for _, _, yk, _ in frames:
            for i in range(min_len):
                acc[i] += yk[i]
        y = [v / len(frames) for v in acc]
        title = f"Channel {first_msg.channel} — {first_msg.sensor_id} (avg {len(frames)} frames)"

    # Basic figure
    plt.figure()
    plt.plot(pos, y, linewidth=1)
    plt.xlabel("Position (m)")
    plt.ylabel(label)
    plt.title(title)
    plt.grid(True)
    plt.tight_layout()

    # Ensure directory exists
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    plt.savefig(out_path, dpi=150)


def main():
    parser = argparse.ArgumentParser(description="Plot strain (or temperature) vs position from /odisi/scan")
    parser.add_argument("--topic", default="/odisi/scan", help="Topic name to subscribe to")
    parser.add_argument("--frames", type=int, default=1, help="Number of frames to average before plotting")
    parser.add_argument("--out", default="/root/ros2_ws/strain_vs_position.png", help="Output PNG path")
    args = parser.parse_args()

    rclpy.init()
    node = _Collector(args.topic, args.frames)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        frames = node.frames
        node.destroy_node()
        rclpy.shutdown()

    if not frames:
        raise SystemExit("No /odisi/scan frames received — is the driver publishing?")

    # Timestamped default if output points to a directory
    out_path = args.out
    if out_path.endswith("/") or (os.path.exists(out_path) and os.path.isdir(out_path)):
        ts = time.strftime("%Y%m%d_%H%M%S")
        out_path = os.path.join(out_path, f"strain_vs_position_{ts}.png")

    _plot(frames, out_path)
    print(f"[plot_once] Saved plot to: {out_path}")


if __name__ == "__main__":
    main()
