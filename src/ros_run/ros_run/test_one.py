import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
class ros_node(Node):
    def __init__(self,name):
        super().__init__(name)
        self.node_pub=self.create_publisher(Twist,'cmd_vel',10)
        self.timer=self.create_timer(0.001,self.call_back)
        self.twist=Twist()
    def call_back(self):
        self.twist.linear.x=10000.0
        self.node_pub.publish(self.twist)
        self.get_logger().info(f'Publishing: {self.twist}')

def main(args=None):
    rclpy.init(args=args)
    node=ros_node('ros_pub')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()