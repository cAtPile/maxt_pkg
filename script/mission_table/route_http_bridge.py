#!/usr/bin/env python3
import json
from http.client import HTTPException
from math import hypot
from time import monotonic
from threading import Lock
from urllib.parse import urljoin
from urllib.request import Request, urlopen

import rospy
from maxt_pkg.msg import QrScanSnapshot, QrServoResult
from geometry_msgs.msg import PoseArray, PoseStamped
from mavros_msgs.msg import GPSRAW, ManualControl, State
from sensor_msgs.msg import NavSatFix, NavSatStatus
from maxt_pkg.t_logger import get_logger

logger = get_logger("route_http_bridge")


class PoseBridge:
    def __init__(self):
        self.url = rospy.get_param("~endpoint_url")
        self.path_url = rospy.get_param("~path_endpoint_url", urljoin(self.url, "path"))
        self.scan_url = rospy.get_param("~scan_endpoint_url", urljoin(self.url, "qr_scan_records"))
        self.target_url = rospy.get_param("~target_endpoint_url", urljoin(self.url, "precise_targets"))
        self.failed_uploads = {}
        self.targets = {}
        self.targets_dirty = False
        self.latest_scan = None
        self.latest_path = None
        self.timeout = rospy.get_param("~timeout_s", 2.0)
        self.latest = None
        self.fix = None
        self.fix_received_at = 0.0
        self.lock = Lock()
        self.flight_state = None
        self.kill_switch = None
        self.control_subscriber = rospy.Subscriber(
            "/mavros/manual_control/control", ManualControl, self.receive_control, queue_size=1
        )
        self.raw_gps = None
        self.state_subscriber = rospy.Subscriber(
            "/mavros/state", State, self.receive_state, queue_size=1
        )
        self.gps_subscriber = rospy.Subscriber(
            "/mavros/gpsstatus/gps1/raw", GPSRAW, self.receive_gps, queue_size=1
        )
        self.subscriber = rospy.Subscriber(
            "/mavros/local_position/pose", PoseStamped, self.receive, queue_size=1
        )

        self.fix_subscriber = rospy.Subscriber(
            "/mavros/global_position/global", NavSatFix, self.receive_fix, queue_size=1
        )
        self.path_subscriber = rospy.Subscriber(
            "/mission_table/path", PoseArray, self.receive_path, queue_size=1
        )

        self.scan_subscriber = rospy.Subscriber(
            "/mission_table/qr_scan_records", QrScanSnapshot, self.receive_scan, queue_size=1
        )

        self.target_subscriber = rospy.Subscriber(
            "/QRCode_pose/servo_result", QrServoResult, self.receive_target, queue_size=100
        )

    def receive_state(self, msg):
        with self.lock:
            self.flight_state = (monotonic(), msg) if msg.connected else None

            if not msg.connected:
                self.kill_switch = None

    def receive_control(self, msg):
        # 本项目 PX4 的 MANUAL_CONTROL 用 buttons 第 12、13 位报告急停开关。
        switch_position = (msg.buttons >> 12) & 3
        value = {1: True, 3: False}.get(switch_position)
        with self.lock:
            self.kill_switch = (monotonic(), value)

    def receive_gps(self, msg):
        # MAVLink 以百分之一为单位编码 HDOP/VDOP，65535 表示未知。
        pdop = None
        if msg.fix_type >= 3 and 65535 not in (msg.eph, msg.epv):
            pdop = hypot(msg.eph, msg.epv) / 100
        with self.lock:
            self.raw_gps = (monotonic(), msg.fix_type, pdop)

    def receive_target(self, msg):
        sample = msg.local_position
        p = sample.point
        with self.lock:
            self.targets[msg.qr_id] = {
                "id": msg.qr_id, "frame_id": sample.header.frame_id,
                "stamp": {"secs": sample.header.stamp.secs, "nsecs": sample.header.stamp.nsecs},
                "x": p.x, "y": p.y, "z": p.z,
            }
            self.targets_dirty = True

    def upload_targets(self):
        with self.lock:
            if not self.targets_dirty:
                return
            points = list(self.targets.values())
            self.targets_dirty = False
        if not self.put(self.target_url, {"points": points}):
            with self.lock:
                self.targets_dirty = True

    def receive_scan(self, msg):
        with self.lock:
            self.latest_scan = msg

    def upload_scan(self):
        with self.lock:
            msg = self.latest_scan
        if msg is None:
            return
        payload = {
            "stamp": {"secs": msg.header.stamp.secs, "nsecs": msg.header.stamp.nsecs},
            "frame_id": msg.header.frame_id,
            "points": [{"id": p.id, "x": p.x, "y": p.y, "count": p.count} for p in msg.points],
        }
        if self.put(self.scan_url, payload):
            with self.lock:
                if self.latest_scan is msg:
                    self.latest_scan = None

    def receive_fix(self, msg):
        valid = (msg.status.status >= NavSatStatus.STATUS_FIX
                 and -90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180)
        with self.lock:
            self.fix = msg if valid else None
            self.fix_received_at = monotonic()

    def receive_path(self, msg):
        payload = {
            "stamp": {"secs": msg.header.stamp.secs, "nsecs": msg.header.stamp.nsecs},
            "waypoint_count": len(msg.poses),
            "waypoints": [{"x": p.position.x, "y": p.position.y} for p in msg.poses],
        }
        with self.lock:
            self.latest_path = payload

    def upload_path(self):
        with self.lock:
            payload = self.latest_path
        if payload is None:
            return
        if self.put(self.path_url, payload):
            with self.lock:
                if self.latest_path is payload:
                    self.latest_path = None

    def receive(self, msg):
        # 网络较慢时只保留最新位姿，避免阻塞 ROS 回调。
        with self.lock:
            self.latest = msg

    def upload(self):
        with self.lock:
            msg = self.latest
            state = self.flight_state
            kill = self.kill_switch
            gps = self.raw_gps
            fix = self.fix if monotonic() - self.fix_received_at <= 2.0 else None
        if msg is None:
            return
        p = msg.pose.position
        q = msg.pose.orientation
        payload = {
            "stamp": {"secs": msg.header.stamp.secs, "nsecs": msg.header.stamp.nsecs},
            "frame_id": msg.header.frame_id,
            "position": {"x": p.x, "y": p.y, "z": p.z},
            "orientation": {"x": q.x, "y": q.y, "z": q.z, "w": q.w},
        }
        now = monotonic()
        flight = state[1] if state and now - state[0] <= 5 else None
        gps_current = gps and now - gps[0] <= 2
        payload.update(armed=flight.armed if flight else None,
                       kill_switch=kill[1] if flight and kill and now - kill[0] <= 2 else None,
                       mode=flight.mode if flight else None,
                       gps_fix_type=gps[1] if gps_current else None,
                       pdop=gps[2] if gps_current else None)
        payload["global_position"] = None
        if fix is not None:
            payload["global_position"] = {
                "latitude": fix.latitude,
                "longitude": fix.longitude,
                "stamp": {"secs": fix.header.stamp.secs, "nsecs": fix.header.stamp.nsecs},
            }
        if self.put(self.url, payload):
            with self.lock:
                if self.latest is msg:
                    self.latest = None

    def put(self, url, payload):
        retry_at = self.failed_uploads.get(url)
        if retry_at is not None and monotonic() < retry_at:
            return False
        try:
            request = Request(url, data=json.dumps(payload).encode("utf-8"),
                              headers={"Content-Type": "application/json"}, method="PUT")
            with urlopen(request, timeout=self.timeout) as response:
                if not 200 <= response.status < 300:
                    raise HTTPException("HTTP %s" % response.status)
        except (HTTPException, OSError, ValueError) as exc:
            if retry_at is None:
                logger.warn("mission_table upload failed (%s): %s", url, exc)
            self.failed_uploads[url] = monotonic() + 5.0
            return False
        if self.failed_uploads.pop(url, None) is not None:
            logger.info("mission_table upload resumed (%s)", url)
        return True


if __name__ == "__main__":
    rospy.init_node("route_http_bridge")
    bridge = PoseBridge()
    rate = rospy.Rate(rospy.get_param("~rate_hz", 20.0))
    while not rospy.is_shutdown():
        bridge.upload_targets()
        bridge.upload_scan()
        bridge.upload_path()
        bridge.upload()
        rate.sleep()
