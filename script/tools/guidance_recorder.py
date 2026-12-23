#!/usr/bin/env python3
import csv
import os
from datetime import datetime
from threading import Lock

import rospy
from geometry_msgs.msg import TwistStamped
from maxt_pkg.msg import GuidanceActionFeedback
from maxt_pkg.t_logger import get_logger

logger = get_logger("guidance_recorder")


def main():
    rospy.init_node("guidance_recorder")
    default_name = datetime.now().strftime("guidance_%Y%m%d_%H%M%S_%f.csv")
    path = os.path.abspath(os.path.expanduser(rospy.get_param("~output", default_name)))
    lock = Lock()
    latest_velocity = None

    def on_velocity(msg):
        nonlocal latest_velocity
        with lock:
            latest_velocity = msg

    with open(path, "x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["goal_id", "feedback_stamp_s", "received_s", "velocity_stamp_s",
                         "vx", "vy", "vz", "error_u", "error_v"])
        stream.flush()

        def on_feedback(msg):
            if not msg.feedback.target_visible:
                return
            received = rospy.Time.now().to_sec()
            with lock:
                if stream.closed:
                    return
                velocity_fields = [""] * 4
                if latest_velocity is not None:
                    v = latest_velocity.twist.linear
                    velocity_fields = [latest_velocity.header.stamp.to_sec(), v.x, v.y, v.z]
                writer.writerow([msg.status.goal_id.id, msg.header.stamp.to_sec(), received]
                                + velocity_fields + [msg.feedback.error_u, msg.feedback.error_v])
                stream.flush()

        rospy.Subscriber("/mavros/local_position/velocity_local", TwistStamped, on_velocity,
                         queue_size=1)
        rospy.Subscriber("/guidance/feedback", GuidanceActionFeedback, on_feedback, queue_size=20)
        logger.info("Waiting for visible guidance feedback. CSV: %s", path)
        rospy.spin()


if __name__ == "__main__":
    main()
