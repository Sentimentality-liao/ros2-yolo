#! /usr/bin/env python3
#-*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool,UInt16,String
import math
import numpy as np
import time
from time import sleep
# from hawkbotcar_laser.common import *

RAD2DEG = 360 / math.pi
class serach(Node):
    def __init__(self,name):
        super().__init__(name)
        self.suber=self.create_subscription(LaserScan,'/scan',self.callback,rclpy.qos.qos_profile_sensor_data)

        #初始化发布间隔时间，避免过于频繁地发布警告信息,间隔时间为2秒
        self.last_publish_time = self.get_clock().now()
        self.publish_interval = rclpy.duration.Duration(seconds=2)

        #扫描角度范围
        self.declare_parameter("LaserAngle",360.0)
        self.LaserAngle = self.get_parameter('LaserAngle').get_parameter_value().double_value

        #响应的最小距离阈值
        self.declare_parameter("ResponseDist",0.1)
        self.ResponseDist = self.get_parameter('ResponseDist').get_parameter_value().double_value


        # self.timer = self.create_timer(0.01,self.on_timer)

    #用于不断初始化节点参数
    # def on_timer(self):
    #     self.LaserAngle = self.get_parameter('LaserAngle').get_parameter_value().double_value
    #     self.ResponseDist = self.get_parameter('ResponseDist').get_parameter_value().double_value

    def callback(self,msg):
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

        #如果最小距离小于响应距离，并且时间间隔大于发布间隔，则发布警告信息
        current_time = self.get_clock().now()
        if minDist <= self.ResponseDist:
            self.get_logger().warn("have dangerous")
            # if (current_time - self.last_publish_time) > self.publish_interval:
            #     self.get_logger().warn("have dangerous")
            #     self.last_publish_time = current_time
        else:
            print("minDist: ", minDist)


def main(args=None):
    rclpy.init(args=args)
    node=serach("search_suber")
    rclpy.spin(node)
    rclpy.shutdown()
 
if __name__=="__main__":
    main()
