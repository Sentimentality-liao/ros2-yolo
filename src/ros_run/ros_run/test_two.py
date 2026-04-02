
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from ros_interface.msg import Action
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool,UInt16,String
import math
import numpy as np



keyboard={
    "run":(1,0,0,0),
    "stop":(0,0,0,0),
    "left":(0,0,0,1),
    "right":(0,0,0,-1)
}
# client_socket=None
RAD2DEG = 360 / math.pi


class publish_node(Node):
    def __init__(self,name):
        super().__init__(name)
        #发布运动消息
        self.pub_node=self.create_publisher(Twist,"/cmd_vel",10)

        #获取雷达的检测距离
        self.sub_node=self.create_subscription(LaserScan,"/scan",self.judge_distance,rclpy.qos.qos_profile_sensor_data)

        #获取运动检测消息，识别的动作，右手的手肘的x和y的坐标
        self.sub_node_two=self.create_subscription(Action,"/camera_node",self.run,10)

        # self.timer_=self.create_timer(0.001,self.run)
        # self.timer_two=self.create_timer(0.1,self.judge_init)
        self.x=self.y=self.z=self.turn=0.0

        #用来判断小车是否可以继续前进
        self.judge_status=True


        self.key="stop"

        #比例系数
        self.error=0.0
        self.kp=1
        self.ki=0.0
        self.kd=0.0
        #错误参数
        self.error=0
        self.last_error=0.0
        self.num_error=0.0


        # #初始化发布间隔时间，避免过于频繁地发布警告信息,间隔时间为1秒
        # self.last_publish_time = self.get_clock().now()
        # self.publish_interval = rclpy.duration.Duration(seconds=1)

        #扫描角度范围
        self.declare_parameter("LaserAngle",360.0)
        self.LaserAngle = self.get_parameter('LaserAngle').get_parameter_value().double_value

        #响应的最小距离阈值
        self.declare_parameter("ResponseDist",0.15)
        self.ResponseDist = self.get_parameter('ResponseDist').get_parameter_value().double_value


#根据动作去操控小车运动
    def run(self,msg):
        # global judge_status
        self.key=msg.action
        if not self.judge_status: self.key="stop"

        # self.error = (320.0 - msg.move_x) / 100
        # self.num_error+=self.error
        # self.output=self.error*self.kp+self.ki*self.num_error+self.kd*(self.error-self.last_error)
        # self.last_error=self.error
        # self.turn=-self.output
        
        if self.key in keyboard:
            self.x,self.y,self.z,self.turn=keyboard[self.key]
            # if self.output>=20:
            #     self.turn=20
            # elif self.output<=-20:
            #     self.turn=-20
            # else:
            #     self.turn=self.output
            # if self.key!="stop":
            #     if self.output>=20:
            #         self.turn=20
            #     elif self.output<=-20:
            #         self.turn=-20
            #     else:
            #         self.turn=self.output
        else:
            self.x=self.y=self.turn=0

        self.error = (320.0 - msg.move_x) / 100
        self.num_error+=self.error
        self.output=self.error*self.kp+self.ki*self.num_error+self.kd*(self.error-self.last_error)
        self.last_error=self.error
        if self.key!="stop":
            self.turn=-self.output
        else:
            self.turn=0

        self.get_logger().info(f"action:{self.key}    error:{self.error}")

        twist=Twist()
        twist.linear.x=float(self.x)
        twist.linear.y=float(self.y)
        twist.linear.z=float(self.z)
        twist.angular.z=float(self.turn)
        self.pub_node.publish(twist)
 
    # def judge_init(self):
    #     self.judge_status=True


#雷达测距功能
    def judge_distance(self,msg):
        if not isinstance(msg,LaserScan): return
        ranges = np.array(msg.ranges)

        #距离和角度的列表
        minDistList = []
        minDistIDList = []

        #判断是否有数据收集到
        for i in range(len(ranges)):
            angle = (msg.angle_min + msg.angle_increment * i) * RAD2DEG
            if angle > 180: angle = angle - 360
            if  abs(angle) < self.LaserAngle and ranges[i] > 0:
                minDistList.append(ranges[i])
                minDistIDList.append(angle)
        if len(minDistList) != 0: 
            minDist = min(minDistList)
            minDistID = minDistIDList[minDistList.index(minDist)]
        else:
            return
        
        #打印附近最短的距离
        # print("minDist: ", minDist)

        #如果最小距离小于响应距离，并且时间间隔大于发布间隔，则发布警告信息,并使小车停止运动
        # current_time = self.get_clock().now()
        if minDist <= self.ResponseDist:
            self.judge_status=False
            self.get_logger().warn("have dangrous")
            # if (current_time - self.last_publish_time) > self.publish_interval:
            #     self.get_logger().warn("have dangerous")
            #     self.last_publish_time = current_time
        else:
            self.judge_status=True





def main(args=None):
    rclpy.init(args=args)
    node=publish_node("pub_node")
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
if __name__=="__main__":
    main()
