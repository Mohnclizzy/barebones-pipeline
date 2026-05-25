#!/usr/bin/env python3
from __future__ import annotations

import json
import os
import threading
import time as pytime
from typing import Dict

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Header

from odisi_msgs.msg import OdisiScan, OdisiStatus
from .omsp_client import OMSPClient
from .parser import (
    parse_metadata,
    parse_measurement,
    MetadataState,
    ParsedFrame,
)


class ODiSIDriver(Node):
    """
    ODiSI OMSP → ROS 2 driver (newest-only publishing).

    - Connects to the ODiSI TCP stream.
    - Parses Metadata / Measurement messages.
    - Keeps ONLY the latest measurement per channel (drops older ones).
    - Publishes /odisi/scan with QoS KEEP_LAST(1) + BEST_EFFORT (no backlog).
    - Publishes /odisi/status as latched (TRANSIENT_LOCAL) so you can read last status anytime.
    """

    def __init__(self) -> None:
        super().__init__("odisi_driver")

        # Parameters
        self.declare_parameter("host", os.environ.get("LUNA_HOST", "127.0.0.1"))
        self.declare_parameter("port", int(os.environ.get("LUNA_PORT", "50000")))
        self.declare_parameter("frame_id", "odisi_frame")
        self.declare_parameter("topic_namespace", "odisi")
        self.declare_parameter("publish_temperature", True)
        self.declare_parameter("reconnect_delay_s", 2.0)

        self.host = self.get_parameter("host").get_parameter_value().string_value
        self.port = self.get_parameter("port").get_parameter_value().integer_value
        self.frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        self.ns = self.get_parameter("topic_namespace").get_parameter_value().string_value
        self.publish_temperature = (
            self.get_parameter("publish_temperature").get_parameter_value().bool_value
        )
        self.reconnect_delay_s = float(
            self.get_parameter("reconnect_delay_s").get_parameter_value().double_value
        )

        # QoS: status is latched, scan is newest-only at DDS level
        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        scan_qos = QoSProfile(depth=1)
        scan_qos.history = HistoryPolicy.KEEP_LAST
        scan_qos.reliability = ReliabilityPolicy.BEST_EFFORT  # drop if slow, never backlog

        self.scan_pub = self.create_publisher(OdisiScan, f"/{self.ns}/scan", scan_qos)
        self.status_pub = self.create_publisher(OdisiStatus, f"/{self.ns}/status", status_qos)

        # State
        self.meta: MetadataState = MetadataState()
        self._latest_lock = threading.Lock()
        self._latest_by_channel: Dict[int, ParsedFrame] = {}

        # Reader thread (TCP → parse → stash latest)
        self._rx_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._rx_thread.start()

        # Fast timer to publish only the freshest frames collected so far
        # (small positive period to avoid busy-looping)
        self.timer = self.create_timer(0.001, self._publish_once)

        self.get_logger().info(f"Connecting to ODiSI at {self.host}:{self.port} ...")

    # ----------- utils ----------

    def _publish_status(self, channel: int, state: str, detail: str) -> None:
        msg = OdisiStatus()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.channel = int(channel)
        msg.state = state
        msg.detail = detail
        self.status_pub.publish(msg)

    # ---------- reader ----------

    def _reader_loop(self) -> None:
        while rclpy.ok():
            client = OMSPClient(self.host, self.port, timeout=5.0)
            try:
                client.connect()
                self._publish_status(0, "connected", f"Connected to {self.host}:{self.port}")

                for raw in client.messages():
                    # raw is a JSON bytes payload (no CRC/NULL trailer)
                    try:
                        msg = json.loads(raw.decode("utf-8"))
                    except Exception as e:
                        self.get_logger().warn(f"JSON decode error: {e}")
                        continue

                    # Detect message type (case-insensitive key)
                    mtype = ""
                    for k, v in msg.items():
                        if k.lower() == "message type":
                            mtype = str(v).lower()
                            break

                    if mtype == "metadata":
                        meta = parse_metadata(msg)
                        if meta:
                            self.meta = meta
                            # Emit a status per known channel
                            for ch, ci in sorted(self.meta.channels.items()):
                                self._publish_status(
                                    ch,
                                    "metadata",
                                    f"{ci.sensor_type}/{ci.units} gages={len(ci.positions_m)}",
                                )

                    elif mtype == "measurement":
                        frame = parse_measurement(msg, self.meta)
                        if frame:
                            # NEWEST-ONLY: overwrite any older frame for this channel
                            with self._latest_lock:
                                self._latest_by_channel[frame.channel] = frame

                    elif mtype == "tare":
                        # Optional: could publish a tare topic in the future
                        pass

                    else:
                        # initial ack or unknown; ignore
                        pass

                self._publish_status(0, "disconnected", "Remote closed connection")

            except Exception as e:
                self._publish_status(0, "error", f"{type(e).__name__}: {e}")

            finally:
                try:
                    client.close()
                except Exception:
                    pass

            # Backoff before reconnect
            pytime.sleep(self.reconnect_delay_s)

    # ----------- publisher -----------

    def _publish_once(self) -> None:
        # Pull and clear newest frames for all channels atomically
        with self._latest_lock:
            if not self._latest_by_channel:
                return
            frames = list(self._latest_by_channel.values())
            self._latest_by_channel.clear()

        # Publish the newest frame per channel
        now = self.get_clock().now().to_msg()
        for frame in frames:
            scan = OdisiScan()
            scan.header = Header()
            scan.header.stamp = now
            scan.header.frame_id = self.frame_id

            scan.channel = int(frame.channel)
            scan.sensor_id = frame.sensor_id

            scan.positions_m = [float(x) for x in frame.positions_m]
            scan.strain_microstrain = [float(x) for x in frame.strain_microstrain]
            if self.publish_temperature:
                scan.temperature_c = [float(x) for x in frame.temperature_c]
            else:
                scan.temperature_c = []

            self.scan_pub.publish(scan)

    # ----------- entry -----------

    @staticmethod
    def main(args=None) -> None:
        rclpy.init(args=args)
        node = ODiSIDriver()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()


def main(args=None) -> None:
    ODiSIDriver.main(args)
