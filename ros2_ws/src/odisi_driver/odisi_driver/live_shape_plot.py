#!/usr/bin/env python3
from __future__ import annotations
import os, argparse, threading
import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import MultiThreadedExecutor
from odisi_msgs.msg import OdisiScan

try:
    # Try relative imports first (when run as module)
    from .shape_model import (
        strains_to_radius_mm,
        strains_grad_to_radius_mm,
        curvature_to_shape,
    )
    from .calib_surface import load_coeffs
except ImportError:
    # Fall back to absolute imports (when run as script)
    from shape_model import (
        strains_to_radius_mm,
        strains_grad_to_radius_mm,
        curvature_to_shape,
    )
    from calib_surface import load_coeffs


def _apply_segment(pos_m: np.ndarray,
                   strain: np.ndarray,
                   radius_mm: np.ndarray,
                   length_m: float,
                   from_where: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Keep only a contiguous segment of requested length (meters) from the start or tip.
    Assumes pos_m is sorted ascending.
    """
    if length_m <= 0:
        return pos_m, strain, radius_mm

    span = pos_m[-1] - pos_m[0]
    L = min(length_m, max(0.0, span))
    if L <= 0:
        return pos_m[:1], strain[:1], radius_mm[:1]

    if from_where == "tip":
        lo = pos_m[-1] - L
        mask = pos_m >= lo
    else:  # "start"
        hi = pos_m[0] + L
        mask = pos_m <= hi

    if not np.any(mask):
        # fallback to at least one point
        return pos_m[-1:], strain[-1:], radius_mm[-1:]
    return pos_m[mask], strain[mask], radius_mm[mask]


class LiveShapePlot(Node):
    def __init__(self, args):
        super().__init__("odisi_live_shape")
        self.args = args
        self.coeffs = None
        if self.args.model == "grad":
            if not self.args.coeffs:
                raise SystemExit("--model grad requires --coeffs path")
            self.coeffs = load_coeffs(self.args.coeffs)

        qos = QoSProfile(depth=1)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(OdisiScan, "/odisi/scan", self._cb, qos)

        self._lock = threading.Lock()
        self._latest = None
        self._last_ns = -1

        self.fig, self.ax = plt.subplots(figsize=(6.5, 6.5), dpi=100)
        (self.line_meas,) = self.ax.plot([], [], linewidth=2)
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.grid(True)
        self.ax.set_aspect("equal", adjustable="datalim")
        if self.args.invert_y:
            self.ax.invert_yaxis()

        os.makedirs(os.path.dirname(self.args.out), exist_ok=True)
        self.create_timer(1.0 / max(1.0, self.args.rate_hz), self._tick)

    def _cb(self, m: OdisiScan):
        if self.args.channel is not None and m.channel != self.args.channel:
            return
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

    def _plot_once(self, m: OdisiScan) -> bool:
        pos_m = np.asarray(m.positions_m, float)
        strain = np.asarray(m.strain_microstrain, float)
        if pos_m.size == 0 or strain.size == 0:
            return False

        mask = np.isfinite(pos_m) & np.isfinite(strain)
        if not mask.any():
            return False
        pos_m, strain = pos_m[mask], strain[mask]
        order = np.argsort(pos_m)
        pos_m, strain = pos_m[order], strain[order]

        # Compute radius on full series (for gradient model smoothing), then crop
        if self.args.model == "grad":
            radius_full = strains_grad_to_radius_mm(
                strain, pos_m, self.coeffs, window=self.args.window
            )
            subtitle = "Grad-surface"
        else:
            radius_full = strains_to_radius_mm(strain)
            subtitle = "Power-law"

        # Keep only requested segment length near start or tip
        pos_m, strain, radius_mm = _apply_segment(
            pos_m, strain, radius_full, self.args.plot_length_m, self.args.segment_from
        )

        # Optional decimation after cropping
        if self.args.max_points and pos_m.size > self.args.max_points:
            step = max(1, pos_m.size // self.args.max_points)
            pos_m, strain, radius_mm = pos_m[::step], strain[::step], radius_mm[::step]

        if pos_m.size < 2:
            return False

        xy = curvature_to_shape(radius_mm, strain, pos_m)
        x, y = xy[:, 0], xy[:, 1]
        print(np.c_[x, y])
        self.line_meas.set_data(x, y)

        seg_txt = ""
        if self.args.plot_length_m > 0:
            seg_txt = f" — last {self.args.plot_length_m:.3f} m" if self.args.segment_from == "tip" \
                      else f" — first {self.args.plot_length_m:.3f} m"

        self.ax.set_title(
            f"Channel {m.channel} — {subtitle}{seg_txt}" + (f" — {m.sensor_id}" if m.sensor_id else "")
        )
        self.ax.relim(); self.ax.autoscale_view()
        ts = m.header.stamp.sec + m.header.stamp.nanosec*1e-9

        dirpath = os.path.join("plots", self.args.recid)
        os.makedirs(dirpath, exist_ok=True)
        self._save_png_atomic(f"plots/"+self.args.recid+f"/frame_{ts:.3f}.png")
        self._save_png_atomic(f"plots/"+self.args.recid+"/a_mobina_plot_this.png")

        return True

    def _save_png_atomic(self, path: str):
        tmp = path + ".tmp.png"
        self.fig.savefig(tmp, format="png", dpi=100)
        os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser(description="Live J-shape plot (power or gradient model)")
    ap.add_argument("--model", choices=["power", "grad"], default="grad",
                    help="Mapping from strain to curvature")
    ap.add_argument("--coeffs", type=str, default="",
                    help="Path to coeffs (.npy/.npz/.json or .mat with SciPy) for --model grad")
    ap.add_argument("--window", type=int, default=100,
                    help="Moving-average window (samples) for strain & gradient")

    ap.add_argument("--plot-length-m", type=float, default=0.0,
                    help="If >0, plot only this length (meters) from --segment-from")
    ap.add_argument("--segment-from", choices=["tip", "start"], default="tip",
                    help="Choose the segment relative to the tip or the start")

    ap.add_argument("--channel", type=int, default=None,
                    help="Only plot this channel")
    ap.add_argument("--rate-hz", type=float, default=5.0,
                    help="PNG refresh rate")
    ap.add_argument("--max-points", type=int, default=1500,
                    help="Decimate polyline for speed")
    ap.add_argument("--invert-y", action="store_true",
                    help="Invert Y axis (to match MATLAB)")
    ap.add_argument("--out", type=str, default="plots/live_shape.png",
                    help="Output PNG path")
    ap.add_argument("--recid", type=str, default="jan8",
                    help="Recording ID")
    args = ap.parse_args()

    rclpy.init()
    node = LiveShapePlot(args)
    try:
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
