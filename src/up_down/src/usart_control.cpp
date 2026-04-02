#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sys/ioctl.h>

#include <array>
#include <boost/asio.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <array>
#include <thread>
#include <sstream>

using namespace std;
using namespace boost::asio;

class MyNode : public rclcpp::Node
{
public:
    MyNode()
    : Node("mynode"),
      sp(iosev, "/dev/ttyUSB0"),
      odom_pose_covariance_({
        {1e-9, 0, 0, 0, 0, 0,
         0, 1e-3, 1e-9, 0, 0, 0,
         0, 0, 1e6, 0, 0, 0,
         0, 0, 0, 1e6, 0, 0,
         0, 0, 0, 0, 1e6, 0,
         0, 0, 0, 0, 0, 1e-9}}),
      odom_twist_covariance_({
        {1e-9, 0, 0, 0, 0, 0,
         0, 1e-3, 1e-9, 0, 0, 0,
         0, 0, 1e6, 0, 0, 0,
         0, 0, 0, 1e6, 0, 0,
         0, 0, 0, 0, 1e6, 0,
         0, 0, 0, 0, 0, 1e-9}})
    {
        serialInit();
        //接收速度指令
        cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
            "cmd_input", 10, std::bind(&MyNode::cmdCallback, this, std::placeholders::_1));


        odom_publisher_ =
            this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);

        tf_broadcaster_ =
            std::make_shared<tf2_ros::TransformBroadcaster>(this);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&MyNode::controlLoop, this)
        );

        RCLCPP_INFO(this->get_logger(), "ROS2 MyNode started");
    }

private:
    // ================= ROS2 =================
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;

    // ================= Serial =================
    boost::asio::io_service iosev;
    boost::asio::serial_port sp;

    // ================= Protocol =================
    const unsigned char header[2] = {0x55, 0xaa};
    const unsigned char ender[2]  = {0x0d, 0x0a};
    void cmdCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        double l_val, r_val, a_val;
        int flag_val;
        
        // 使用 stringstream 解析字符串 "250 250 0 0"
        std::stringstream ss(msg->data);
        if (ss >> l_val >> r_val >> a_val >> flag_val) {
            RCLCPP_INFO(this->get_logger(), "Executing: L:%.2f R:%.2f Flag:%d", l_val, r_val, flag_val);
            //flag为1是左转，flag为2是右转
            // 调用你原有的发送函数
            writeSpeed(l_val, r_val, static_cast<unsigned char>(flag_val));
        } else {
            RCLCPP_ERROR(this->get_logger(), "Invalid input format! Use: 'L R A Flag'");
        }
    }
    union sendData {
        short d;
        unsigned char data[2];
    } leftVelSet, rightVelSet;

    union receiveData {
        short d;
        unsigned char data[2];
    } leftVelNow, rightVelNow, angleNow;

    std::array<double, 36> odom_pose_covariance_;
    std::array<double, 36> odom_twist_covariance_;
    // ================= CRC =================
    unsigned char getCrc8(unsigned char *ptr, unsigned short len)
    {
        unsigned char crc = 0;
        while (len--) {
            crc ^= *ptr++;
            for (unsigned char i = 0; i < 8; i++) {
                if (crc & 0x01)
                    crc = (crc >> 1) ^ 0x8C;
                else
                    crc >>= 1;
            }
        }
        return crc;
    }

    // ================= Serial Init =================
    void serialInit()
    {
        sp.set_option(serial_port::baud_rate(115200));
        sp.set_option(serial_port::flow_control(serial_port::flow_control::none));
        sp.set_option(serial_port::parity(serial_port::parity::none));
        sp.set_option(serial_port::stop_bits(serial_port::stop_bits::one));
        sp.set_option(serial_port::character_size(8));

        // 清空底层驱动的输入输出缓冲区 (针对 Linux)
        tcflush(sp.lowest_layer().native_handle(), TCIOFLUSH);
    }

    // ================= Write Speed =================
    void writeSpeed(double Left_v, double Right_v, unsigned char ctrlFlag)
    {
        unsigned char buf[13] = {0};
        int length = 7;

        leftVelSet.d  = Left_v;
        rightVelSet.d = Right_v;

        buf[0] = header[0];
        buf[1] = header[1];
        buf[2] = length;

        for (int i = 0; i < 2; i++) {
            buf[i + 3] = leftVelSet.data[i];
            buf[i + 5] = rightVelSet.data[i];
        }

        buf[3 + length - 1] = ctrlFlag;
        buf[3 + length] = getCrc8(buf, 3 + length);
        buf[3 + length + 1] = ender[0];
        buf[3 + length + 2] = ender[1];

        boost::asio::write(sp, boost::asio::buffer(buf));
    }

    // ================= Read Speed =================
    bool readSpeed(double &Left_v, double &Right_v, double &Angle, unsigned char &ctrlFlag)
    {
        boost::system::error_code err;
        int bytes_available = 0;

        // 使用系统调用获取缓冲区可读字节数
        ::ioctl(sp.native_handle(), FIONREAD, &bytes_available);

        // 如果不足一个完整包的长度，直接返回，不阻塞
        if (bytes_available < 13) {
            return false; 
        }

        unsigned char buf[13] = {0};

        // 1. 读取第一个字节并检查包头
        boost::asio::read(sp, boost::asio::buffer(&buf[0], 1), err);
        if (err || buf[0] != 0x55) {
            // 如果不是包头，丢弃该字节，让下次循环继续找
            return false;
        }

        // 2. 既然已经确认有足够的字节，读取剩下的 12 个字节
        boost::asio::read(sp, boost::asio::buffer(&buf[1], 12), err);
        if (err) return false;

        // 3. 验证第二个包头和 CRC (这部分保持你原来的解析逻辑)
        if (buf[1] != 0xAA) return false;
        
        unsigned char length = buf[2];
        if (getCrc8(buf, 3 + length) != buf[3 + length]) {
            return false;
        }

        // 4. 数据解析与赋值 (这步很重要，确保变量被更新)
        leftVelNow.data[0]  = buf[3];
        leftVelNow.data[1]  = buf[4];
        rightVelNow.data[0] = buf[5];
        rightVelNow.data[1] = buf[6];
        angleNow.data[0]    = buf[7];
        angleNow.data[1]    = buf[8];
        ctrlFlag = buf[9];

        Left_v  = static_cast<double>(leftVelNow.d);
        Right_v = static_cast<double>(rightVelNow.d);
        Angle   = static_cast<double>(angleNow.d)/100.0;

        return true;
    }


    // ================= Control Loop =================
    void controlLoop()
    {
        double l, r, a;
        unsigned char f;
        bool has_new_data = false;

        // 重点：通过 while 循环把缓冲区里积压的所有包都读一遍
        // 最终 l, r, a 存的是最后一个（也就是最新的）包的数据
        while (readSpeed(l, r, a, f)) {
            has_new_data = true;
        }

        if (has_new_data) {
            if(f){
                RCLCPP_INFO(this->get_logger(),"MPU error!!!!");
            }
            else RCLCPP_INFO(this->get_logger(), "Newest Data: L:%.2f R:%.2f  angle:%.2f", l, r, a);
            // 这里执行你的发布逻辑（odom, tf等）
        }
    }
};
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MyNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}