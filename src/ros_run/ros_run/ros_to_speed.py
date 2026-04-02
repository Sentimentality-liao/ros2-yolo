import rclpy
from rclpy.node import Node

class ros_speed(Node):
    def __init__(self,name):
        super().__init__(name)
        self.suber=self.create_subscription()

def main(args=None):
    rclpy.init(args=args)
    node=ros_speed("ros_to_speed")
    rclpy.spin(node)
    rclpy.shutdown()

if __name__=="__main__":
    main()