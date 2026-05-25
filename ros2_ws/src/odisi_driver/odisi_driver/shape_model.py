#!/usr/bin/env python3
from __future__ import annotations
import numpy as np
try:
    from .calib_surface import custom_surface
except ImportError:
    from calib_surface import custom_surface

def _forward_fill_nan(arr: np.ndarray) -> np.ndarray:
    if arr.ndim != 1:
        raise ValueError("forward fill expects a 1-D array")
    out = arr.copy()
    if out.size == 0:
        return out
    valid = np.isfinite(out)
    if not valid.any():
        return np.zeros_like(out)
    idx = np.where(valid, np.arange(out.size), 0)
    np.maximum.accumulate(idx, out=idx)
    out[~valid] = out[idx[~valid]]
    first_valid = np.argmax(valid)
    out[:first_valid] = out[first_valid]
    return out

def _movmean_nan(x: np.ndarray, window: int) -> np.ndarray:
    """Moving average that ignores NaNs (like MATLAB movmean)."""
    if window <= 1:
        return x.copy()
    x = np.asarray(x, float)
    m = np.isfinite(x).astype(float)
    x0 = np.nan_to_num(x, nan=0.0)
    k = np.ones(int(window), float)
    num = np.convolve(x0, k, mode="same")
    den = np.convolve(m,  k, mode="same")
    den = np.maximum(den, 1e-9)
    return num / den

# -------- power-law model (existing) --------
def strains_to_radius_mm(strain_ue: np.ndarray) -> np.ndarray:
    s = np.asarray(strain_ue, dtype=float)
    if np.isnan(s).any():
        s = _forward_fill_nan(s)
    a_pos, e_pos = 113549, 0.939654
    a_neg, e_neg = 189450, 0.996898
    out = np.empty_like(s, dtype=float)
    pos = s > 0
    neg = ~pos
    eps = 1e-9
    out[pos] = a_pos * np.maximum(np.abs(s[pos]), eps) ** (-e_pos)
    out[neg] = a_neg * np.maximum(np.abs(s[neg]), eps) ** (-e_neg)
    return np.clip(out, 1.0, 1e7)

# -------- gradient-based model --------
def strains_grad_to_radius_mm(strain_ue: np.ndarray,
                              positions_m: np.ndarray,
                              coeffs: np.ndarray,
                              window: int = 100) -> np.ndarray:
    """
    Compute radius via calibrated surface:
        curvature[1/mm] = custom_surface( ε[µε], dε/dx[µε/mm], coeffs )
        radius[mm] = 1 / curvature
    Steps:
      - movmean(x, window) on strain
      - gradient w.r.t. position in mm
      - movmean on gradient
      - surface -> curvature -> radius
    """
    s = np.asarray(strain_ue, float)
    x_m = np.asarray(positions_m, float)
    if s.size == 0 or x_m.size != s.size:
        return np.zeros_like(s, float)

    # Smooth strain (ignore NaNs)
    s = _movmean_nan(s, window)
    # Compute gradient w.r.t. millimeters using sample coordinates
    x_mm = x_m * 1000.0
    # np.gradient can take the sample coordinates vector
    try:
        g = np.gradient(s, x_mm)
    except Exception:
        # fallback: assume near-uniform spacing
        dx = np.median(np.diff(x_mm)) if x_mm.size > 1 else 1.0
        g = np.gradient(s, dx)
    # Smooth gradient
    g = _movmean_nan(g, window)

    # Map (strain, grad) -> curvature (1/mm)
    curv = custom_surface(s, g, coeffs)
    # Avoid divide by zero or negative (already clipped >=0)
    with np.errstate(divide="ignore", invalid="ignore"):
        r_mm = np.where(curv > 0.0, 1.0 / curv, np.inf)

    # Keep reasonable bounds
    return np.clip(r_mm, 1.0, 1e9)

def curvature_to_shape(radius_mm: np.ndarray,
                       strain_ue: np.ndarray,
                       x_axis_m: np.ndarray) -> np.ndarray:
    r_mm = np.asarray(radius_mm, float)
    s_ue = np.asarray(strain_ue, float)
    x_m = np.asarray(x_axis_m, float)
    n = x_m.size
    if n == 0:
        return np.zeros((0, 2), float)
    if np.isnan(r_mm).any(): r_mm = _forward_fill_nan(r_mm)
    if np.isnan(s_ue).any(): s_ue = _forward_fill_nan(s_ue)

    ds = np.empty_like(x_m)
    ds[0] = 0.0
    if n > 1:
        ds[1:] = np.diff(x_m)

    # Calculate dtheta for each segment
    dtheta = (ds * 1000.0) / np.maximum(r_mm, 1e-9)

    # Apply sign based on strain at EACH point (like MATLAB)
    # Positive strain → no flip
    # Negative strain → flip sign
    sign = np.where(s_ue > 0, 1.0, -1.0)
    dtheta *= sign

    theta = np.cumsum(dtheta)
    dx = np.cos(theta) * ds
    dy = np.sin(theta) * ds

    # Set first point to actual position instead of [0,0]
    x = np.cumsum(dx)
    y = np.cumsum(dy)

    # Offset x to start at the first gauge position
    x = x + x_m[0]

    return np.stack([x, y], axis=1)
