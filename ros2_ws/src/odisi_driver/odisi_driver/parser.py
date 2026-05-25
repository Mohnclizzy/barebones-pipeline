from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, Any, List, Optional, Tuple
import json

@dataclass
class ChannelInfo:
    channel: int
    sensor_name: str = ""
    sensor_serial: str = ""
    sensor_type: str = ""   # "strain", "temperature", "SC Temperature" (case-insensitive)
    units: str = ""         # "microstrain" or "deg C"
    spacing_mm: Optional[float] = None  # "gage pitch (mm)" or "spacing (mm)"
    gages_mm: List[float] = field(default_factory=list)      # individual gage locations (mm)
    segments: List[Tuple[float, int]] = field(default_factory=list)  # (start_mm, size)
    positions_m: List[float] = field(default_factory=list)   # full ordered list for measurement mapping (gages then segments), in meters

@dataclass
class MetadataState:
    product: str = ""
    system_serial: str = ""
    measurement_rate_hz: Optional[float] = None
    channels: Dict[int, ChannelInfo] = field(default_factory=dict)

def _get_case_insensitive(d: Dict[str, Any], key: str, default=None):
    for k, v in d.items():
        if k.lower() == key.lower():
            return v
    return default

def build_positions_for_channel(ch: ChannelInfo) -> List[float]:
    """Construct the ordered positions array (meters) for a channel: gages first, then each segment vector."""
    positions_mm: List[float] = []
    # gages (explicit locations)
    positions_mm.extend(ch.gages_mm)
    # segments: contiguous vectors
    pitch = ch.spacing_mm or 0.0
    for start_mm, size in ch.segments:
        if pitch and size > 0:
            positions_mm.extend([start_mm + i * pitch for i in range(size)])
        else:
            # If spacing is unknown, at least append start and fill with +0 for size
            positions_mm.extend([start_mm for _ in range(max(size, 0))])
    # Convert to meters
    return [mm / 1000.0 for mm in positions_mm]

def parse_metadata(msg: Dict[str, Any]) -> Optional[MetadataState]:
    if _get_case_insensitive(msg, "message type", "") != "metadata":
        return None
    st = MetadataState()
    st.product = _get_case_insensitive(msg, "product", "") or ""
    st.system_serial = _get_case_insensitive(msg, "system serial number", "") or ""
    st.measurement_rate_hz = _get_case_insensitive(msg, "measurement rate", None)

    sensors = _get_case_insensitive(msg, "sensors", []) or []
    for s in sensors:
        ch_num = int(_get_case_insensitive(s, "channel", 0) or 0)
        ci = ChannelInfo(channel=ch_num)
        ci.sensor_name = _get_case_insensitive(s, "sensor name", "") or ""
        ci.sensor_serial = _get_case_insensitive(s, "sensor serial number", "") or ""
        ci.sensor_type = str(_get_case_insensitive(s, "sensor type", "") or "").lower()
        ci.units = str(_get_case_insensitive(s, "units", "") or "")
        # Spacing: field name may be "gage pitch (mm)" or "spacing (mm)"
        spacing = _get_case_insensitive(s, "gage pitch (mm)", None)
        if spacing is None:
            spacing = _get_case_insensitive(s, "spacing (mm)", None)
        try:
            ci.spacing_mm = float(spacing) if spacing is not None else None
        except Exception:
            ci.spacing_mm = None

        # Gages
        gages = _get_case_insensitive(s, "gages", []) or []
        for g in gages:
            loc = _get_case_insensitive(g, "location (mm)", None)
            try:
                ci.gages_mm.append(float(loc))
            except Exception:
                pass

        # Segments
        segments = _get_case_insensitive(s, "segments", []) or []
        for seg in segments:
            start = _get_case_insensitive(seg, "location (mm)", None)
            size = _get_case_insensitive(seg, "size", None)
            try:
                start = float(start)
                size = int(size)
                ci.segments.append((start, size))
            except Exception:
                pass

        ci.positions_m = build_positions_for_channel(ci)
        st.channels[ch_num] = ci

    return st

@dataclass
class ParsedFrame:
    channel: int
    sensor_id: str
    positions_m: List[float]
    strain_microstrain: List[float]
    temperature_c: List[float]

def parse_measurement(msg: Dict[str, Any], meta: MetadataState) -> Optional[ParsedFrame]:
    if _get_case_insensitive(msg, "message type", "") != "measurement":
        return None
    ch = int(_get_case_insensitive(msg, "channel", 0) or 0)
    data = _get_case_insensitive(msg, "data", [])
    if not isinstance(data, list):
        return None
    # Map to positions via metadata
    ci = meta.channels.get(ch)
    if not ci:
        # No metadata yet for this channel—can't construct positions; publish data-only as strain by default
        return ParsedFrame(channel=ch, sensor_id="", positions_m=[], strain_microstrain=[float(x) if x is not None else float('nan') for x in data], temperature_c=[])

    # Trim/align if sizes mismatch (shouldn't per spec)
    n = min(len(data), len(ci.positions_m))
    values = [float(x) if x is not None else float('nan') for x in data[:n]]
    positions = ci.positions_m[:n]

    # Decide whether these are strain or temperature based on sensor_type/units
    units = ci.units.lower().strip()
    s_type = ci.sensor_type.lower().strip()
    strain, temp = [], []
    if "deg" in units or "temp" in s_type:
        temp = values
    else:
        strain = values

    sensor_id = ci.sensor_name or ci.sensor_serial or ""
    return ParsedFrame(channel=ch, sensor_id=sensor_id, positions_m=positions, strain_microstrain=strain, temperature_c=temp)
