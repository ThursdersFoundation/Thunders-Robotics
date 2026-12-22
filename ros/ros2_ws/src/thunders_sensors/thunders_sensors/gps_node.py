#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# GPS node: NMEA 0183 over serial (u-blox or NEO-6M style module), parsed
# with a small built-in reader (no pynmea2 dependency). Publishes
# sensor_msgs/NavSatFix on /gps/fix and a human readable status string.

"""GPS node (NMEA over serial) for the Thunders platform."""

from __future__ import annotations

import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


def nmea_to_degrees(value: float) -> float:
    """Convert NMEA ddmm.mmmm into decimal degrees."""
    degrees = int(value // 100)
    minutes = value - degrees * 100
    return degrees + minutes / 60.0


def parse_gga(fields: list) -> dict:
    """Parse the GGA sentence fields (after '$GPGGA' split)."""
    fix = {
        "latitude": None,
        "longitude": None,
        "altitude": None,
        "fix_quality": int(fields[6]) if len(fields) > 6 and fields[6] else 0,
        "satellites": int(fields[7]) if len(fields) > 7 and fields[7] else 0,
        "hdop": float(fields[8]) if len(fields) > 8 and fields[8] else None,
    }
    if len(fields) > 9 and fields[7] and fields[8] and fields[2] and fields[4]:
        try:
            fix["latitude"] = nmea_to_degrees(float(fields[2]))
            if fields[3] == "S":
                fix["latitude"] = -fix["latitude"]
            fix["longitude"] = nmea_to_degrees(float(fields[4]))
            if fields[5] == "W":
                fix["longitude"] = -fix["longitude"]
            fix["altitude"] = float(fields[9]) if fields[9] else None
        except (ValueError, IndexError):
            fix["latitude"] = None
            fix["longitude"] = None
    return fix


class GpsNode(Node):
    """Reads NMEA sentences and publishes /gps/fix."""

    def __init__(self) -> None:
        super().__init__("gps_node")

        self.declare_parameter("port", "/dev/ttyUSB1")
        self.declare_parameter("baudrate", 9600)
        self.declare_parameter("frame_id", "gps_link")
        self.declare_parameter("reconnect_interval_sec", 2.0)

        self._port = str(self.get_parameter("port").value)
        self._baud = int(self.get_parameter("baudrate").value)
        self._frame = str(self.get_parameter("frame_id").value)
        self._reconnect = float(self.get_parameter("reconnect_interval_sec").value)

        self._serial = None
        self._io_lock = threading.Lock()
        self._stop_requested = False

        self.pub_fix = self.create_publisher(NavSatFix, "gps/fix", QOS_SENSOR)
        self.pub_status = self.create_publisher(String, "gps/status", QOS_SENSOR)

        self._reader = threading.Thread(
            target=self._reader_loop, name="gps-reader", daemon=True)
        self._reader.start()
        self.get_logger().info("gps_node: %s @ %d baud", self._port, self._baud)

    def _open_port(self) -> bool:
        if self._serial is not None:
            return True
        try:
            import serial  # pyserial

            self._serial = serial.Serial(self._port, self._baud, timeout=1.0)
            self.get_logger().info("GPS serial port %s opened", self._port)
            return True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                "cannot open GPS %s: %s (retrying)", self._port, exc)
            return False

    def _reader_loop(self) -> None:
        while not self._stop_requested and rclpy.ok():
            if not self._open_port():
                time.sleep(self._reconnect)
                continue
            try:
                with self._io_lock:
                    line = self._serial.readline().decode(
                        "ascii", errors="replace").strip()
            except Exception:  # noqa: BLE001
                with self._io_lock:
                    try:
                        self._serial.close()
                    except Exception:  # noqa: BLE001
                        pass
                    self._serial = None
                continue
            if line.startswith(("$GPGGA", "$GNGGA")):
                self._handle_gga(line)

    def _handle_gga(self, sentence: str) -> None:
        fields = sentence.split(",")
        fix = parse_gga(fields)

        status = String()
        if fix["latitude"] is not None:
            status.data = (
                f"fix quality {fix['fix_quality']}, {fix['satellites']} sats, "
                f"hdop {fix['hdop']}")
        else:
            status.data = f"no fix (quality {fix['fix_quality']})"
        self.pub_status.publish(status)

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame
        if fix["latitude"] is not None and fix["fix_quality"] > 0:
            msg.status.status = (
                NavSatStatus.STATUS_GBAS_FIX if fix["fix_quality"] >= 2
                else NavSatStatus.STATUS_FIX)
            msg.status.service = NavSatStatus.SERVICE_GPS
            msg.latitude = fix["latitude"]
            msg.longitude = fix["longitude"]
            msg.altitude = fix["altitude"] if fix["altitude"] is not None else 0.0
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            hdop = fix["hdop"] if fix["hdop"] else 2.0
            var = (hdop * hdop) * 25.0  # rough horizontal variance model
            msg.position_covariance = [var, 0.0, 0.0,
                                       0.0, var, 0.0,
                                       0.0, 0.0, 4.0 * var]
        else:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.pub_fix.publish(msg)

    def destroy_node(self) -> bool:
        self._stop_requested = True
        with self._io_lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:  # noqa: BLE001
                    pass
                self._serial = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
