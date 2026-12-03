#!/usr/bin/env python3
import json
from threading import Lock
from urllib.error import URLError
from urllib.parse import urljoin
from urllib.request import Request, urlopen

import rospy
from geometry_msgs.msg import PoseArray, PoseStamped


class PoseBridge:
    def __init__(self):
        self.url = rospy.get_param("~endpoint_url")
        self.path_url = rospy.get_param("~path_endpoint_url", urljoin(self.url, "path"))
        self.latest_path = None
        self.timeout = rospy.get_param("~timeout_s", 2.0)
        self.latest = None
        self.lock = Lock()
        self.subscriber = rospy.Subscriber(
            "/mavros/local_position/pose", PoseStamped, self.receive, queue_size=1
        )

        self.path_subscriber = rospy.Subscriber(
            "/mission_table/path", PoseArray, self.receive_path, queue_size=1
        )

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
    rate = rospy.Rate(rospy.get_param("~rate_hz", 2.0))
    while not rospy.is_shutdown():
        bridge.upload_path()
        bridge.upload()
        rate.sleep()
