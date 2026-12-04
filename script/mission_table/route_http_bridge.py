#!/usr/bin/env python3
import json
from time import monotonic
from threading import Lock
from urllib.error import URLError
from urllib.parse import urljoin
from urllib.request import Request, urlopen

import rospy
from maxt_pkg.msg import QrScanSnapshot, QrServoResult
from geometry_msgs.msg import PoseArray, PoseStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus


class PoseBridge:
    def __init__(self):
        self.url = rospy.get_param("~endpoint_url")
        self.path_url = rospy.get_param("~path_endpoint_url", urljoin(self.url, "path"))
        self.scan_url = rospy.get_param("~scan_endpoint_url", urljoin(self.url, "qr_scan_records"))
        self.target_url = rospy.get_param("~target_endpoint_url", urljoin(self.url, "precise_targets"))
        self.targets = {}
        self.targets_dirty = False
        self.latest_scan = None
        self.latest_path = None
        self.timeout = rospy.get_param("~timeout_s", 2.0)
        self.latest = None
        self.fix = None
        self.fix_received_at = 0.0
        self.lock = Lock()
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
        with self.lock:
            self.latest_path = msg

    def upload_path(self):
        with self.lock:
            msg = self.latest_path
        if msg is None:
            return
        payload = {
            "stamp": {"secs": msg.header.stamp.secs, "nsecs": msg.header.stamp.nsecs},
            "waypoint_count": len(msg.poses),
            "waypoints": [{"x": p.position.x, "y": p.position.y} for p in msg.poses],
        }
        if self.put(self.path_url, payload):
            with self.lock:
                if self.latest_path is msg:
                    self.latest_path = None

    def receive(self, msg):
        # 网络较慢时只保留最新位姿，避免阻塞 ROS 回调。
        with self.lock:
            self.latest = msg

    def upload(self):
        with self.lock:
            msg = self.latest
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
        request = Request(url, data=json.dumps(payload).encode("utf-8"),
                          headers={"Content-Type": "application/json"}, method="PUT")
        try:
            with urlopen(request, timeout=self.timeout) as response:
                if not 200 <= response.status < 300:
                    rospy.logwarn_throttle(5, "mission_table HTTP %s" % response.status)
                    return False
        except (URLError, OSError) as exc:
            rospy.logwarn_throttle(5, "mission_table upload failed: %s" % exc)
            return False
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
