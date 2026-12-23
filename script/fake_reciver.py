#!/usr/bin/env python3
"""打印二维码伺服结果并回复接收确认。"""

import rospy
from maxt_pkg.msg import QrServoResult
from std_msgs.msg import Bool
from maxt_pkg.t_logger import get_logger

logger = get_logger("fake_reciver")


class FakeReceiver:
    def __init__(self):
        self.ack_pub = rospy.Publisher("QRCode_pose/ack", Bool, queue_size=10)
        self.result_sub = rospy.Subscriber(
            "/QRCode_pose/servo_result", QrServoResult, self.receive_result, queue_size=10
        )
        logger.info("二维码接收器已就绪，等待伺服结果")

    def receive_result(self, message):
        logger.info("已收到二维码编号：%s", message.qr_id)
        logger.info("已收到定位信息：\n%s", message.fix)
        self.ack_pub.publish(Bool(data=True))


if __name__ == "__main__":
    rospy.init_node("fake_reciver")
    receiver = FakeReceiver()
    rospy.spin()
