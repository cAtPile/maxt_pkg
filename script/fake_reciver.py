#!/usr/bin/env python3
"""打印二维码编号和经纬度，收到经纬度后回复接收确认。"""

import rospy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, String


class FakeReceiver:
    def __init__(self):
        self.ack_pub = rospy.Publisher("QRCode_pose/ack", Bool, queue_size=10)
        self.pose_sub = rospy.Subscriber(
            "QRCode_pose/Global_pose", NavSatFix, self.receive_pose, queue_size=10
        )
        self.msg_sub = rospy.Subscriber(
            "/QRCode_pose/msg", String, self.receive_msg, queue_size=10
        )
        rospy.loginfo("二维码接收器已就绪，等待编号和经纬度消息")

    def receive_msg(self, message):
        rospy.loginfo("已收到二维码编号：%s", message.data)

    def receive_pose(self, message):
        rospy.loginfo("已收到经纬度信息：\n%s", message)
        self.ack_pub.publish(Bool(data=True))


if __name__ == "__main__":
    rospy.init_node("fake_reciver")
    receiver = FakeReceiver()
    rospy.spin()
