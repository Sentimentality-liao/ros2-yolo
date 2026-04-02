# import pyttsx3
# a=pyttsx3.init()
# a.say("你好")
# a.runAndWait()

from vosk import Model,KaldiRecognizer
import pyaudio
import wave
import json
import threading
import subprocess
import time
import os
import re
class Ros2NodeThread(threading.Thread):
    def __init__(self, name, script_path):
        super().__init__()
        self.name = name
        self.script_path = script_path
        self.process = None
        self.stop_event = threading.Event()

    def run(self):
        command=None
        if self.name=="垃圾识别":
            # command=f"python {self.script_path}"
            # self.process = subprocess.Popen(command, shell=True)
            # print(f"[{self.name}] 启动进程: {self.script_path}, PID={self.process.pid}")
            command = """
            source ~/anaconda3/etc/profile.d/conda.sh && \
            conda activate ros_run && \
            source ~/dev_ws/install/setup.bash && \
            ros2 run ros_run test_two & 
            ros2 run camera_ros camera_ros &
            wait
            """

            # 用bash -c执行，确保ROS环境被加载
            self.process = subprocess.Popen(['bash', '-c', command])
            print(f"{self.name}启动，PID={self.process.pid}")

        # elif self.name=="垃圾识别":
        #     path=r"E:\pcharm\waste\.venv\Scripts\python.exe"
        #     command=f"{path} {self.script_path}"
        #     # command = f"{sys.executable} {self.script_path}"
        #     self.process = subprocess.Popen(command, shell=True)
        #     print(f"[{self.name}] 启动进程: {self.script_path}, PID={self.process.pid}")

        # #windows
        # elif self.name == "垃圾识别":
        #     # 指定 waste 项目的虚拟环境 Python
        #     path = r"E:\pcharm\waste\.venv\Scripts\python.exe"
        #     command = [path, self.script_path]
        #
        #     # 清理环境变量，避免继承别的虚拟环境
        #     clean_env = os.environ.copy()
        #     for key in list(clean_env.keys()):
        #         if "VIRTUAL_ENV" in key or "PYTHONPATH" in key or "PYTHONHOME" in key:
        #             clean_env.pop(key)
        #
        #     self.process = subprocess.Popen(command, env=clean_env)
        #     print(f"[{self.name}] 启动进程: {self.script_path}, PID={self.process.pid}")

        #ubuntu
        elif self.name == "心跳识别":
            # self.process = subprocess.Popen([
            #     "gnome-terminal", "--", "bash", "-c",
            #     "cd /home/hawkbot/project/heartbeat && exec ./Heartbeat"
            # ])
            # command = "cd /home/hawkbot/project/heartbeat && ./Heartbeat"
            # self.process = subprocess.Popen(
            #     ["gnome-terminal", "--", "bash", "-c", command]
            # )
            command = ["./Heartbeat"]
            self.process = subprocess.Popen(command,cwd="/home/hawkbot/project/heartbeat")
            print(f"[{self.name}] 启动进程: {self.script_path}, PID={self.process.pid}")

        # 线程中监控子进程及停止信号
        while not self.stop_event.is_set():
            # 检查子进程是否结束
            if self.process.poll() is not None:
                print(f"{self.name} 进程自然退出")
                break
            time.sleep(0.5)

        # 停止事件触发，终止子进程
        if self.process.poll() is None:
            print(f"[{self.name}] 收到终止信号，杀死进程")
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                print("子进程未响应，强制杀死")
                self.process.kill()

    def stop(self):
        self.stop_event.set()
def main():
    threads={}
    script_map={"垃圾识别":"/home/hawkbot/dev_ws/src/ros_run","心跳识别":"//home/hawkbot/project/heartbeat/Heartbeat"}
    #创建一个线程来运行语音识别
    #加载模型
    a=Model("/home/hawkbot/project/say/vosk-model-small-cn-0.22")
    #创建麦克风对象
    b=pyaudio.PyAudio()
    #接收麦克风
    c=b.open(
        #16位深度音频数据
        format=pyaudio.paInt16,
        #声道，单声道
        channels=1,
        #采样率
        rate=16000,
        #从麦克风获取数据
        input=True,
        #每次读取数据块大小
        frames_per_buffer=4000
    )
    #创建语音识别器
    d=KaldiRecognizer(a,16000)
    print("start vosk")
    try:
        while True:
            #从麦克风读取数据
            e = c.read(4000, exception_on_overflow=False)
            #如果读取到数据
            if d.AcceptWaveform(e):
                #实时输出识别结果
                f=d.Result()
                g=json.loads(f)['text'].replace(' ','')
                print(f"识别结果: {g}")

                start_match = re.search(r".*(开始|启动|开启)(.+)$", g)
                stop_match = re.search(r".*(停止|终止|关闭)(.+)$", g)


                if start_match:

                    #识别到的是我要开始垃圾识别，start_match.group(0)=我要，start_match.group(1)=开始,start_match.group(2)=垃圾识别
                    name = start_match.group(2)

                    script_path = script_map.get(name)
                    if name not in script_map:
                        print(f"未知任务: {name}")
                    elif name in threads:
                        print(f"{name} 已经在运行")
                    else:
                        t = Ros2NodeThread(name, script_path)
                        t.start()
                        threads[name] = t
                        print(f"启动 {name}")


                elif stop_match:
                    name = stop_match.group(2)
                    if name in threads:
                        t = threads.pop(name)
                        t.stop()
                        t.join()
                        print(f"停止进程 {name}")
                    else:
                        print(f"{name} 没有在运行")



    except KeyboardInterrupt:
        for name, t in threads.items():
            t.stop()
            t.join()
        c.stop_stream()
        c.close()
        b.terminate()
if __name__=="__main__":
    main()