#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge

TOPIC = "/itl/camera/image_raw"
OUT = "/home/djb/WorkBuddy/RM/lecture03_homework/sample_frame.png"

class Saver(Node):
    def __init__(self):
        super().__init__("frame_saver")
        self.bridge = CvBridge()
        self.done = False
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(Image, TOPIC, self.cb, qos)

    def cb(self, msg: Image):
        if self.done:
            return
        self.done = True
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        cv2.imwrite(OUT, img)
        stamp = msg.header.stamp
        print("===== 同帧留样元信息 =====")
        print("话题名 topic:", TOPIC)
        print("分辨率 width x height:", msg.width, "x", msg.height)
        print("发布编码 encoding:", msg.encoding)
        print("保存格式: PNG (无损)")
        print("header.stamp: sec=%d nanosec=%d" % (stamp.sec, stamp.nanosec))
        print("header.frame_id:", msg.header.frame_id)
        print("已保存到:", OUT)
        rclpy.shutdown()

def main():
    rclpy.init()
    node = Saver()
    rclpy.spin(node)
    node.destroy_node()

if __name__ == "__main__":
    main()
