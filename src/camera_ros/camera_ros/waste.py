from ultralytics import YOLO
import cv2
import time
import threading

import rclpy
from rclpy.node import Node
from ros_interface.msg import Action

# from adafruit_servokit import ServoKit

# Kit=ServoKit(channels=16)


class wasteros(Node):
    def __init__(self,name):
        super.__init__(name)
        self.actionSub=self.create_subscription(Action,"/camera_node",self.get_action,10)

        #false表示桶盖为关闭状态
        self.time_judge=False
        self.select_name={"可回收垃圾":[0,1],"有害垃圾":[90,2],"厨余垃圾":[180,3],"其他垃圾":[270,4]}
        # select_name={"recyclable garbage":0,"hazardous waste":90,"kitchen waste":180,"Other garbage":270}

        self.model=YOLO("/home/hawkbot/project/waste/runs/detect/train/weights/best.pt")
        self.cap = cv2.VideoCapture(1)  # 摄像头索引，0 为默认摄像头
        if not self.cap.isOpened():
            raise RuntimeError("无法打开摄像头")

        self.fps_time = time.time()
        self.name = "不明物体"
        self.number=0

#让垃圾桶保持5秒打开状态
        self.timer=threading.Timer(5,select,args={self.name,self.number})

    def get_action(self,msg):
        self.action=msg.action

#转到特定垃圾桶
    def select(self,names,number):
        # Kit.servo[number].angle = 0
        self.time_judge=False
    def camera_waste(self):
        while True:
            ret, frame = self.cap.read()
            if not ret:
                break

            # 直接把 numpy frame 传给模型（Ultralytics 支持 numpy array input）
            results = self.model(frame)  # 也可使用 model.predict(frame) 或 model(frame, stream=True)


            # results 是 Results 列表（通常只有一个元素）；迭代 boxes
            for res in results:  # 通常只有一个 result 对应一张图
                a = float(0)
                b = 0
                c=None

                boxes = res.boxes  # Boxes object
                if boxes is None:
                    continue
                for box in boxes:
                    # 获取坐标、置信度、类别索引
                    xyxy = box.xyxy[0].tolist()  # [x1, y1, x2, y2]
                    conf = float(box.conf[0])    # 置信度
                    cls_id = int(box.cls[0])     # 类别索引
                    if a<conf:
                        a=conf
                        b=cls_id
                        c=xyxy
                    cls_name = self.model.names.get(b, str(b))
                    name=cls_name

                    # 在画面上画框与文字
                    x1, y1, x2, y2 = map(int, xyxy)
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    label = f"{cls_name} {conf:.2f}"
                    cv2.putText(frame, label, (x1, y1 - 6),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                # 打印到控制台
                print(f"{name} {a:.2f} ")

                # if name in select_name:
                #     print(f"角度是{select_name[name]}")

                # if not time_judge:
                #     if name in select_name:
                #         Kit.servo[0].angle=select_name[name][0]
                #         if self.action == "":
                #             pass
                #         self.time_judge=True
                #     timer.start()
                    



                # if name in select_name:
                #     Kit.servo[0].angle = select_name[name]
            #         Kit.servo[1].angle = 90
                # time.sleep(5)
                # Kit.servo[1].angle = 0

            # 显示 FPS
            fps = 1.0 / (time.time() - self.fps_time + 1e-6)
            self.fps_time = time.time()
            cv2.putText(frame, f"FPS: {fps:.1f}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)

            cv2.imshow("YOLOv8 Webcam", frame)
            key = cv2.waitKey(1)
            if key == 27:  # ESC 退出
                break

        self.cap.release()
        cv2.destroyAllWindows()


# a=YOLO(r'E:\pcharm\yolov4\runs\detect\train\weights\best.pt')
# a(r'E:\pcharm\yolov4\tupian\15.png',show=True,save=False)
# results=a(r'E:\pcharm\yolov4\tupian\15.png')
# b=float(0.0)
# c=0
# for r in results:
#     for box in r.boxes:
#         cls = int(box.cls[0])          # 类别ID
#         conf = float(box.conf[0])      # 置信度
#         xyxy = box.xyxy[0].tolist()    # 边界框 [x1, y1, x2, y2]
#         if b<conf:
#             b=conf
#             c=cls
#     print(f"类别: {a.names[c]}, 置信度: {b:.2f}, 位置: {xyxy}")
def main():
    camera_waste();