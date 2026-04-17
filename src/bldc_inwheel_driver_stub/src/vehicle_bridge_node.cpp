#include <memory>
#include <string>
#include <functional>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <cstring>

#include <fcntl.h>
#include <unistd.h>
#include <termios.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class VehicleBridgeNode : public rclcpp::Node
{
public:
  VehicleBridgeNode()
  : Node("vehicle_bridge_node"),
    target_speed_(0.0f),
    target_steer_(0.0f),
    serial_fd_(-1),
    serial_connected_(false)
  {
    this->declare_parameter<std::string>("port", "/dev/ttyACM0");
    this->declare_parameter<int>("baudrate", 115200);
    this->declare_parameter<double>("tx_rate_hz", 20.0);

    port_ = this->get_parameter("port").as_string();
    baudrate_ = this->get_parameter("baudrate").as_int();
    tx_rate_hz_ = this->get_parameter("tx_rate_hz").as_double();

    target_speed_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/target_speed", 10,
      std::bind(&VehicleBridgeNode::targetSpeedCallback, this, std::placeholders::_1));

    target_steer_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/target_steer", 10,
      std::bind(&VehicleBridgeNode::targetSteerCallback, this, std::placeholders::_1));

    mcu_status_pub_ = this->create_publisher<std_msgs::msg::String>("/mcu_status", 10);

    openSerialPort();

    const auto period_ms = static_cast<int>(1000.0 / tx_rate_hz_);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(period_ms),
      std::bind(&VehicleBridgeNode::timerCallback, this));

    RCLCPP_INFO(this->get_logger(), "vehicle_bridge_node started");
    RCLCPP_INFO(this->get_logger(), "Serial port: %s | baudrate: %d | tx_rate: %.1f Hz",
                port_.c_str(), baudrate_, tx_rate_hz_);
  }

  ~VehicleBridgeNode()
  {
    if (serial_fd_ >= 0) {
      close(serial_fd_);
    }
  }

private:
  void targetSpeedCallback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    target_speed_ = msg->data;
  }

  void targetSteerCallback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    target_steer_ = msg->data;
  }

  void timerCallback()
  {
    std::string packet = makeCommandPacket();

    if (serial_connected_) {
      writeSerial(packet);
    }

    std_msgs::msg::String status_msg;
    if (serial_connected_) {
      status_msg.data = "BRIDGE_OK";
    } else {
      status_msg.data = "SERIAL_NOT_CONNECTED";
    }
    mcu_status_pub_->publish(status_msg);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "TX packet: %s",
      packet.c_str());
  }

  std::string makeCommandPacket()
  {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "CMD,"
        << target_speed_ << ","
        << target_steer_
        << "\n";
    return oss.str();
  }

  void openSerialPort()
  {
    serial_fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (serial_fd_ < 0) {
      RCLCPP_WARN(this->get_logger(),
                  "Failed to open serial port %s. Running in log-only mode.",
                  port_.c_str());
      serial_connected_ = false;
      return;
    }

    struct termios tty;
    std::memset(&tty, 0, sizeof tty);

    if (tcgetattr(serial_fd_, &tty) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcgetattr failed");
      close(serial_fd_);
      serial_fd_ = -1;
      serial_connected_ = false;
      return;
    }

    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_iflag &= ~IGNBRK;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 5;

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcsetattr failed");
      close(serial_fd_);
      serial_fd_ = -1;
      serial_connected_ = false;
      return;
    }

    serial_connected_ = true;
    RCLCPP_INFO(this->get_logger(), "Serial port opened successfully");
  }

  void writeSerial(const std::string & data)
  {
    if (serial_fd_ < 0) {
      return;
    }

    const ssize_t bytes_written = write(serial_fd_, data.c_str(), data.size());
    if (bytes_written < 0) {
      RCLCPP_WARN(this->get_logger(), "Serial write failed");
    }
  }

  float target_speed_;
  float target_steer_;

  int serial_fd_;
  bool serial_connected_;
  std::string port_;
  int baudrate_;
  double tx_rate_hz_;

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr target_speed_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr target_steer_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mcu_status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleBridgeNode>());
  rclcpp::shutdown();
  return 0;
}