
# mediapipe人工智能工具包
import mediapipe as mp
import numpy as np
import threading
from BaseML import Classification as cls

# 导入opencv-python
import cv2
import time
from PIL import Image as PILImage, ImageFont, ImageDraw
 
import json
import time
from cv_bridge import CvBridge
from sensor_msgs.msg import Image as RosImage
import rclpy
from rclpy.node import Node
from ros_interface.msg import Action

from ultralytics import YOLO
from adafruit_servokit import ServoKit

import sys
import subprocess

print(sys.executable)

send_flag = True
first_time = time.perf_counter()
# 指定分类标签
label = ['handsup', 'hello', 'hug', 'stand']
# 载入已保存YOLO模型
model21 = cls('KNN')
model21.load('/home/hawkbot/project/mediapipe/checkpoints/mediapipe_pose_KNN_mode.pkl')

# str_pos = "stand"
y_pred21 = None
# 导入solution
mp_pose = mp.solutions.pose

# # 导入绘图函数
mp_drawing = mp.solutions.drawing_utils

# 导入模型
pose = mp_pose.Pose(static_image_mode=False,        # 是静态图片还是连续视频帧
                    model_complexity=1,            # 选择人体姿态关键点检测模型，0性能差但快，2性能好但慢，1介于两者之间
                    smooth_landmarks=True,         # 是否平滑关键点
                    min_detection_confidence=0.7,  # 置信度阈值
                    min_tracking_confidence=0.5)   # 追踪阈值

#显示图像中文
def paint_chinese_opencv(img, text, pos, color=(255, 0, 0), font_size=30):
    img_pil = PILImage.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(img_pil)
    font = ImageFont.truetype("NotoSansCJK-Bold.ttc", font_size, encoding="utf-8")
    draw.text(pos, text, font=font, fill=color)  # 明确指定 font 和 fill
    return cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)

#基于规则的,计算某两个节点的家教
def get_angle(v1, v2):
    angle = np.dot(v1, v2) / (np.sqrt(np.sum(v1 * v1)) * np.sqrt(np.sum(v2 * v2)))
    angle = np.arccos(angle) / 3.14 * 180

    cross = v2[0] * v1[1] - v2[1] * v1[0]
    if cross < 0:
        angle = - angle
    return angle

#计算两点距离
def calculate_point_len(x1,y1,x2,y2):
    len=(((x2-x1)**2)+((y2-y1)**2))**0.5
    return len

#推理动作
def get_pos(pose_features):
    global y_pred21
    pose_features = [pose_features]
    y_pred21, scores = model21.inference(pose_features)
    if scores is not None:
        return label[int(y_pred21[0])], scores[0]
    else:
        return label[int(y_pred21[0])], None



class camera_node(Node):
    def __init__(self,name):
        super().__init__(name)
        self.pub_camera=self.create_publisher(Action,"/camera_node",10)
        self.left_arm=[320.0,0.0]
        self.right_arm=[320.0,0.0]
        self.str_pos="stand"

        self.left_arm_exist=False
        self.right_arm_exist=False

        self.name="不明物体"
        self.last_number=1
        self.select_name_level={"可回收垃圾":[0,1],"有害垃圾":[90,2],"厨余垃圾":[180,3],"其他垃圾":[270,4]}

        #false为垃圾桶盖关闭
        self.time_judge=False
        self.timer=threading.Timer(5,self.select_args,args=(self.name,self.last_number))
 

        #载入垃圾识别模型
        self.model=YOLO('/home/hawkbot/project/waste/runs/detect/train/weights/best.pt')

    #5秒后关闭垃圾桶盖
    def select_args(self,names,last_number):
        print("垃圾桶盖已经关闭")
        # Kit.servo[self.last_number].angle = 0
        self.time_judge=False

    def camera(self):
        global send_flag
        # 获取摄像头，传入0表示获取系统默认摄像头
        cap = cv2.VideoCapture(0)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        # 无限循环，直到break被触发
        while cap.isOpened():
            # self.get_logger().info(f"{self.str_pos}:left_arm: {self.left_arm}    right_arm: {self.right_arm}  action:{self.action}")

            # 获取画面
            ret, frame = cap.read()
            if not ret:
                break
            h_, w_, _ = frame.shape
            cx, cy = w_ // 2, h_ // 2
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)

            frame = cv2.flip(frame, 1)  # 镜像操作
            ## !!!处理帧函数
            frame = self.process_frame(frame)

            if self.right_arm[0]>=370:
                self.action="turn_left"
            elif self.right_arm[0]<=270:
                self.action="turn_right"
            else:
                if self.str_pos=="stand":
                    self.action="stop"
                else:
                    self.action="run"

            msg=Action()
            msg.action=self.action
            msg.move_x=float(self.right_arm[0])
            msg.move_y=float(self.right_arm[1])
            self.pub_camera.publish(msg)
            #YOLO识别垃圾
            if self.left_arm_exist or self.right_arm_exist:
                self.left_arm_exist=self.right_arm_exist=False
                results=self.model.predict(frame, verbose=False)
                for res in results:  # 通常只有一个 result 对应一张图

                    #手上垃圾种类的置信度
                    a = float(0)
                    #垃圾的类别索引
                    b = 0
                    #框的坐标
                    c=None
                    last_center_len=0
                    boxes = res.boxes  # Boxes object
                    #没有识别到则切换下一帧
                    if boxes is None:
                        continue

                    #处理每一个识别到的对象
                    for box in boxes:
                        # 获取坐标、置信度、类别索引
                        xyxy = box.xyxy[0].tolist()  # [x1, y1, x2, y2]
                        x1, y1, x2, y2 = map(int, xyxy)   #把 xyxy 里的每一个元素都转换为 int 类型，然后再依次赋值给 x1, y1, x2, y2
                        conf = float(box.conf[0])    # 置信度
                        cls_id = int(box.cls[0])     # 类别索引
                        center_point=((x2+x1)/2,(y2+y1)/2)
                        # if a<conf:
                        #     a=conf
                        #     b=cls_id
                        # cls_name = self.model.names.get(b, str(b))
                        # self.name=cls_name

                        #计算离手最近的垃圾
                        if calculate_point_len(self.right_arm[0],center_point[0],self.right_arm[1],center_point[1])<last_center_len:
                            a=conf
                            b=cls_id
                            last_center_len=calculate_point_len(self.right_arm[0],center_point[0],self.right_arm[1],center_point[1])
                        elif calculate_point_len(self.right_arm[0],center_point[0],self.right_arm[1],center_point[1])==last_center_len:
                            if conf>a:
                                a=conf
                                b=cls_id
                        
                        cls_name = self.model.names.get(b, str(b))
                        self.name=cls_name

                        # 在画面上画框与文字

                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        # label = f"{cls_name} {conf:.2f}"
                        # cv2.putText(frame, label, (x1, y1 - 6),
                        #             cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                        frame = paint_chinese_opencv(frame, f"{cls_name} {conf:.2f}", (x1, y1 -20), (0, 255, 0), 25)

                    #如果是run的动作就打开桶盖，否则只能识别出垃圾种类
                    if not self.time_judge:
                        # Kit.servo[0].angle=self.select_name_level[self.name][0]
                        if self.action=="run":
                            self.time_judge=True
                            #将特定垃圾桶转到面前
                            self.last_number=self.select_name_level[self.name][1]
                            #开启垃圾桶盖
                            # Kit.servo[self.last_number].angle=90
                            print(f"垃圾种类为{self.name} {a:.2f}，垃圾桶盖已经打开")
                            self.timer = threading.Timer(5, self.select_args, args=(self.name, self.last_number))
                            self.timer.start()
                            


            # 展示处理后的三通道图像
            cv2.namedWindow('my_window', cv2.WINDOW_NORMAL)
            cv2.imshow('my_window', frame)


            if cv2.waitKey(1) in [ord('q'), 27]:  # 按键盘上的q或esc退出（在英文输入法下）
                break

        # 关闭摄像头
        cap.release()

        # 关闭图像窗口
        cv2.destroyAllWindows()

    #一般是处理单张图像
    def process_frame(self,img):
        global first_time
        global send_flag
        global y_pred21
        # 记录该帧开始处理的时间
        start_time = time.time()

        # 获取图像宽高
        h, w = img.shape[0], img.shape[1]

        
        # BGR转RGB
        img_RGB = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        # 将RGB图像输入模型，获取预测结果
        results = pose.process(img_RGB)
        

        # 存储关键点的具体位置
        data = []


        if results and results.pose_landmarks:  # 若检测出人体关键点
            # 可视化关键点及骨架连线
            mp_drawing.draw_landmarks(img, results.pose_landmarks, mp_pose.POSE_CONNECTIONS)

            for i in range(33):  # 遍历所有33个关键点，可视化

                # 获取该关键点的三维坐标
                cx = int(results.pose_landmarks.landmark[i].x * w)
                cy = int(results.pose_landmarks.landmark[i].y * h)
                cz = results.pose_landmarks.landmark[i].z
                # 获得data的位置
                data.extend([results.pose_landmarks.landmark[i].x, results.pose_landmarks.landmark[i].y, results.pose_landmarks.landmark[i].z])
                radius = 10
                if i == 0:  # 鼻尖
                    img = cv2.circle(img,(cx,cy), radius, (0,0,255), -1)
                elif i in [11,12]:  # 肩膀
                    img = cv2.circle(img,(cx,cy), radius, (223,155,6), -1)
                elif i in [23,24]:  # 髋关节
                    img = cv2.circle(img,(cx,cy), radius, (1,240,255), -1)
                elif i in [13,14]:  # 胳膊肘
                    # if i==14:
                    #     self.left_arm[0]=cx
                    #     self.left_arm[1]=cy
                    #     self.left_arm_exist=True
                    # else :
                    #     self.right_arm[0]=cx
                    #     self.right_arm[1]=cy
                    #     self.right_arm_exist=True
                    img = cv2.circle(img,(cx,cy), radius, (140,47,240), -1)
                elif i in [25,26]:  # 膝盖
                    img = cv2.circle(img,(cx,cy), radius, (0,0,255), -1)
                elif i in [15,16,27,28]:  # 手腕和脚腕
                    if i==16:
                        self.left_arm[0]=cx
                        self.left_arm[1]=cy
                        self.left_arm_exist=True
                        img = cv2.circle(img,(cx,cy), radius, (0,0,0), -1)
                    elif i==15:
                        self.right_arm[0]=cx
                        self.right_arm[1]=cy
                        self.right_arm_exist=True
                        img = cv2.circle(img,(cx,cy), radius, (0,0,0), -1)
                    else:
                        img = cv2.circle(img,(cx,cy), radius, (223,155,60), -1)
                elif i in [17,19,21]:  # 左手
                    img = cv2.circle(img,(cx,cy), radius, (94,218,121), -1)
                elif i in [18,20,22]:  # 右手
                    img = cv2.circle(img,(cx,cy), radius, (16,144,247), -1)
                elif i in [27,29,31]:  # 左脚
                    img = cv2.circle(img,(cx,cy), radius, (29,123,243), -1)
                elif i in [28,30,32]:  # 右脚
                    img = cv2.circle(img,(cx,cy), radius, (193,182,255), -1)
                elif i in [9,10]:  # 嘴
                    img = cv2.circle(img,(cx,cy), radius, (205,235,255), -1)
                elif i in [1,2,3,4,5,6,7,8]:  # 眼及脸颊
                    img = cv2.circle(img,(cx,cy), radius, (94,218,121), -1)
                else:  # 其它关键点
                    img = cv2.circle(img,(cx,cy), radius, (0,255,0), -1)
            str_pos_tmp, scores = get_pos(data)
            current_time = time.perf_counter()
            if current_time - first_time >= 1.2:  # 检查是否已经过了1.2秒
                self.str_pos, scores = get_pos(data)
                if self.str_pos != str_pos_tmp:
                    self.str_pos = "stand"
                first_time = current_time  # 重置起始时间
                # if str_pos != "stand":
                #     send_flag = True
            if scores is not None:
                score_text = f"{scores[int(y_pred21[0])] * 100:.2f}%"  # 乘以100并添加百分号
            else:
                score_text = ''
            # img = paint_chinese_opencv(img, self.str_pos + "：" + score_text, (h/2, 5), (255, 0, 0), h/10)
            img = paint_chinese_opencv(img, self.str_pos + "：" + score_text, (5, int(h*0.1)), (255, 0, 0), int(h/15))
        else:
            scaler = 1
            failure_str = 'No Person'
            img = cv2.putText(img, failure_str, (25 * scaler, 100 * scaler), cv2.FONT_HERSHEY_SIMPLEX, 1.25 * scaler, (255, 0, 255), 2 * scaler)

        # 记录该帧处理完毕的时间
        end_time = time.time()
        # 计算每秒处理图像帧数FPS
        FPS = 1/(end_time - start_time)

        scaler = 1
        # 在图像上写FPS数值，参数依次为：图片，添加的文字，左上角坐标，字体，字体大小，颜色，字体粗细
        img = cv2.putText(img, 'FPS  '+str(int(FPS)), (25 * scaler, 50 * scaler), cv2.FONT_HERSHEY_SIMPLEX, 1.25 * scaler, (255, 0, 255), 2 * scaler)
        return img

def main(args=None):
    rclpy.init(args=args)
    node=camera_node("select_action")
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,))
    ros_thread.start()

    node.camera()   # 主线程跑 OpenCV

    rclpy.shutdown()
    ros_thread.join()
if __name__ == '__main__':
    main()
    # camera_thread = threading.Thread(target=camera)
    # camera_thread.start()