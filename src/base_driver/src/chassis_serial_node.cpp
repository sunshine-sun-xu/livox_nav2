#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

constexpr uint8_t kFrameHeader = 0xAA;
constexpr uint8_t kFrameTypeControl = 0x01;
constexpr uint8_t kFrameTail = 0x55;
constexpr size_t kFrameSize = 36;

speed_t to_baud_constant(int baud_rate)
{
  switch (baud_rate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    default:
      throw std::invalid_argument("Unsupported baud rate");
  }
}

}  // namespace

class ChassisSerialNode : public rclcpp::Node
{
public:
  ChassisSerialNode()
  : Node("chassis_serial_node"), serial_fd_(-1), last_cmd_time_(this->now())
  {
    port_name_ = this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    baud_rate_ = this->declare_parameter<int>("baud_rate", 115200);
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    send_rate_hz_ = this->declare_parameter<double>("send_rate_hz", 20.0);
    command_timeout_sec_ = this->declare_parameter<double>("command_timeout_sec", 0.5);
    startup_zero_frames_ = this->declare_parameter<int>("startup_zero_frames", 5);
    shutdown_zero_frames_ = this->declare_parameter<int>("shutdown_zero_frames", 5);

    if (send_rate_hz_ <= 0.0) {
      throw std::invalid_argument("send_rate_hz must be > 0");
    }
    if (command_timeout_sec_ <= 0.0) {
      throw std::invalid_argument("command_timeout_sec must be > 0");
    }

    open_serial();

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_,
      rclcpp::QoS(rclcpp::KeepLast(20)),
      std::bind(&ChassisSerialNode::cmd_callback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / send_rate_hz_);
    send_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ChassisSerialNode::send_timer_callback, this));

    send_zero_frames(startup_zero_frames_);

    RCLCPP_INFO(
      this->get_logger(),
      "chassis_serial_node started: port=%s baud=%d topic=%s rate=%.1fHz timeout=%.2fs",
      port_name_.c_str(),
      baud_rate_,
      cmd_vel_topic_.c_str(),
      send_rate_hz_,
      command_timeout_sec_);
  }

  ~ChassisSerialNode() override
  {
    send_zero_frames(shutdown_zero_frames_);
    if (serial_fd_ >= 0) {
      close(serial_fd_);
      serial_fd_ = -1;
    }
  }

private:
  void open_serial()
  {
    serial_fd_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (serial_fd_ < 0) {
      throw std::runtime_error(
              "Failed to open serial port " + port_name_ + ": " + std::strerror(errno));
    }

    termios tty{};
    if (tcgetattr(serial_fd_, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      throw std::runtime_error("tcgetattr failed: " + std::string(std::strerror(errno)));
    }

    cfmakeraw(&tty);
    const auto baud = to_baud_constant(baud_rate_);
    cfsetispeed(&tty, baud);
    cfsetospeed(&tty, baud);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      throw std::runtime_error("tcsetattr failed: " + std::string(std::strerror(errno)));
    }

    tcflush(serial_fd_, TCIOFLUSH);
  }

  void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    last_cmd_[0] = static_cast<float>(msg->linear.x);
    last_cmd_[1] = static_cast<float>(-msg->linear.y);
    last_cmd_[2] = static_cast<float>(msg->angular.z);
    last_cmd_time_ = this->now();
  }

  std::array<uint8_t, kFrameSize> build_frame(float vx, float vy, float wz) const
  {
    std::array<uint8_t, kFrameSize> frame{};
    std::array<float, 8> data{{vx, vy, wz, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};

    frame[0] = kFrameHeader;
    frame[1] = kFrameTypeControl;
    std::memcpy(frame.data() + 2, data.data(), sizeof(data));

    uint8_t checksum = 0;
    for (size_t i = 1; i <= 33; ++i) {
      checksum = static_cast<uint8_t>(checksum + frame[i]);
    }
    frame[34] = checksum;
    frame[35] = kFrameTail;

    return frame;
  }

  void write_frame(const std::array<uint8_t, kFrameSize> & frame)
  {
    if (serial_fd_ < 0) {
      return;
    }

    const auto written = write(serial_fd_, frame.data(), frame.size());
    if (written < 0) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Serial write failed: %s",
        std::strerror(errno));
      return;
    }
    if (static_cast<size_t>(written) != frame.size()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Short serial write: wrote %zd of %zu bytes",
        written,
        frame.size());
    }
  }

  void send_zero_frames(int count)
  {
    if (serial_fd_ < 0) {
      return;
    }
    const auto zero_frame = build_frame(0.0f, 0.0f, 0.0f);
    for (int i = 0; i < count; ++i) {
      write_frame(zero_frame);
      usleep(50000);
    }
  }

  void send_timer_callback()
  {
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;

    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      const auto age = (this->now() - last_cmd_time_).seconds();
      if (age <= command_timeout_sec_) {
        vx = last_cmd_[0];
        vy = last_cmd_[1];
        wz = last_cmd_[2];
      }
    }

    write_frame(build_frame(vx, vy, wz));
  }

  int serial_fd_;
  int baud_rate_;
  int startup_zero_frames_;
  int shutdown_zero_frames_;
  double send_rate_hz_;
  double command_timeout_sec_;
  std::string port_name_;
  std::string cmd_vel_topic_;
  std::array<float, 3> last_cmd_{{0.0f, 0.0f, 0.0f}};
  rclcpp::Time last_cmd_time_;
  std::mutex cmd_mutex_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr send_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ChassisSerialNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
