import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class CameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_publisher')

        # 创建发布者，消息类型是 Image，话题名 /camera/image_raw
        self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)

        # 创建定时器，周期 0.03s（约 30FPS）
        self.timer = self.create_timer(0.03, self.timer_callback)

        # OpenCV 读取摄像头（索引 0 可改成 1/2，取决于你的 /dev/videoX）
        self.cap = cv2.VideoCapture(1)
        if not self.cap.isOpened():
            self.get_logger().error("无法打开摄像头！")
            exit(1)

        self.bridge = CvBridge()

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn("获取摄像头帧失败")
            return

        # 转换 OpenCV 图像到 ROS2 Image 消息
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')

        # 发布消息
        self.publisher_.publish(msg)
        self.get_logger().info("发布一帧图像")

    def destroy_node(self):
        # 释放摄像头资源
        if self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("摄像头发布节点已退出")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
