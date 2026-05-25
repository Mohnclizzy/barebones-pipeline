#!/usr/bin/env python3
"""
Gradient-based calibration surface.

- custom_surface(strain, grad, c) -> curvature [1/mm]
- load_coeffs(path) -> numpy array of shape (12,)
  Supports .npy/.npz/.json natively. Tries .mat if SciPy is available.
"""

from __future__ import annotations
import json
import os
from typing import Iterable
import numpy as np


def custom_surface(strain_ue: np.ndarray,
                   grad_ue_per_mm: np.ndarray,
                   c: np.ndarray) -> np.ndarray:
    """
    Piecewise elliptical model (your MATLAB 'customSurface'):
      For ε >= 0:
        h = c1*100; k = c2*(-10); a = c3*100; b = c4; A = c5; m = c6*1e-3
      For ε < 0:
        h = c7*(-100); k = c8*10; a = c9*100; b = c10; A = c11; m = c12*1e-3
      r = sqrt(((x-h)cosA + (y-k)sinA)^2/a^2 + ((x-h)sinA - (y-k)cosA)^2/b^2)
      z = r*m         (z is curvature in 1/mm)
    """
    x = np.asarray(strain_ue, dtype=float)
    y = np.asarray(grad_ue_per_mm, dtype=float)
    c = np.asarray(c, dtype=float).reshape(-1)
    if c.size != 12:
        raise ValueError(f"Expected 12 coeffs, got {c.size}")

    out = np.empty_like(x, dtype=float)

    pos = x >= 0
    neg = ~pos

    # Positive side params
    if np.any(pos):
        h = c[0] * 100.0
        k = c[1] * (-10.0)
        a = c[2] * 100.0
        b = c[3]
        A = c[4]
        m = c[5] * 1e-3
        cosA, sinA = np.cos(A), np.sin(A)
        xp, yp = x[pos] - h, y[pos] - k
        r = np.sqrt(((xp * cosA + yp * sinA) ** 2) / (a * a) +
                    ((xp * sinA - yp * cosA) ** 2) / (b * b))
        out[pos] = r * m

    # Negative side params
    if np.any(neg):
        h = c[6] * (-100.0)
        k = c[7] * 10.0
        a = c[8] * 100.0
        b = c[9]
        A = c[10]
        m = c[11] * 1e-3
        cosA, sinA = np.cos(A), np.sin(A)
        xn, yn = x[neg] - h, y[neg] - k
        r = np.sqrt(((xn * cosA + yn * sinA) ** 2) / (a * a) +
                    ((xn * sinA - yn * cosA) ** 2) / (b * b))
        out[neg] = r * m

    # Ensure non-negative curvature
    out = np.clip(out, 0.0, np.inf)
    return out  # [1/mm]


def _first_numeric(a) -> np.ndarray:
    """Pick the first 1D numeric array field from a loaded dict-like."""
    for v in a.values():
        arr = np.asarray(v)
        if arr.ndim == 1 and np.issubdtype(arr.dtype, np.number):
            return arr
        # unwrap small structs like {'coeff_sol': array}
        if isinstance(v, dict):
            try:
                return _first_numeric(v)
            except Exception:
                pass
    raise ValueError("No 1-D numeric array found in file.")


def load_coeffs(path: str) -> np.ndarray:
    """
    Load coefficients from:
      - .npy: array of shape (12,)
      - .npz: key 'coeffs' or first 1D array
      - .json: {"coeffs":[...12 numbers...]}
      - .mat: key 'coeff_sol' (or first 1D array) if SciPy is available
    """
    path = os.path.expanduser(path)
    ext = os.path.splitext(path)[1].lower()

    if ext == ".npy":
        c = np.load(path)
        return np.asarray(c, float).reshape(-1)

    if ext == ".npz":
        z = np.load(path)
        if "coeffs" in z:
            return np.asarray(z["coeffs"], float).reshape(-1)
        return _first_numeric(z)

    if ext == ".json":
        with open(path, "r") as f:
            data = json.load(f)
        if isinstance(data, dict) and "coeffs" in data:
            return np.asarray(data["coeffs"], float).reshape(-1)
        # Allow raw list
        if isinstance(data, (list, tuple)):
            return np.asarray(data, float).reshape(-1)
        raise ValueError("JSON must contain 'coeffs' or be a list.")

    if ext == ".mat":
        try:
            from scipy.io import loadmat  # type: ignore
        except Exception as e:
            raise RuntimeError(
                "Loading .mat requires SciPy. Install with:\n"
                "  apt-get update && apt-get install -y --no-install-recommends python3-scipy"
            ) from e
        mat = loadmat(path, squeeze_me=True, struct_as_record=False)
        if "coeff_sol" in mat:
            return np.asarray(mat["coeff_sol"], float).reshape(-1)
        return _first_numeric(mat)

    raise ValueError(f"Unsupported coeff file: {path} (use .npy/.npz/.json/.mat)")
