#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class CameraSubscriber(Node):
    def __init__(self):
        super().__init__('camera_subscriber')
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',   # 话题名要和 publisher 保持一致
            self.listener_callback,
            10)
        self.bridge = CvBridge()
        self.get_logger().info("Camera subscriber has started, waiting for images...")

    def listener_callback(self, msg):
        # 将 ROS Image 转成 OpenCV 格式
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 显示图像
        cv2.imshow("Camera Subscriber", frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = CameraSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
