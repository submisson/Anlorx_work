#include "can_envelope.hpp"

#include <can_msgs/msg/frame.hpp>
#include <rclcpp/rclcpp.hpp>
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <system_error>

namespace gateway
{
using Can = can_msgs::msg::Frame;
using namespace std::chrono_literals;

// All callbacks run in the same mutually exclusive group. No blocking accept,
// receive thread or queue of commands that could survive a reconnection.
class Bridge : public rclcpp::Node
{
  int server_{-1}, peer_{-1};
  Packet input_{};
  size_t used_{};
  int64_t connected_{};
  std::chrono::steady_clock::time_point last_rx_{};
  rclcpp::Publisher<Can>::SharedPtr raw_;
  rclcpp::Subscription<Can>::SharedPtr cmd_;
  rclcpp::TimerBase::SharedPtr timer_;

  void disconnect()
  {
    if (peer_ >= 0) ::close(peer_);
    peer_ = -1;
    used_ = 0;
    RCLCPP_WARN(get_logger(), "CAN gateway disconnected");
  }

  void receive()
  {
    if (peer_ < 0) {
      peer_ = ::accept4(server_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
      if (peer_ < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "CAN accept failed");
        return;
      }
      const int one = 1;
      ::setsockopt(peer_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      connected_ = now().nanoseconds();
      last_rx_ = std::chrono::steady_clock::now();
      RCLCPP_INFO(get_logger(), "CAN gateway connected");
    }
    if (std::chrono::steady_clock::now() - last_rx_ > 1s) return disconnect();
    for (int n = 0; n < 128; ++n) {
      const auto count = ::recv(peer_, input_.data() + used_, input_.size() - used_, 0);
      if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return;
      if (count <= 0) return disconnect();
      used_ += static_cast<size_t>(count);
      if (used_ != input_.size()) continue;
      used_ = 0;
      Frame frame;
      if (!unpack(input_, frame)) continue;
      last_rx_ = std::chrono::steady_clock::now();
      Can out;
      out.header.stamp = now();
      out.id = frame.id;
      out.is_extended = frame.extended;
      out.dlc = 8;
      out.data = frame.data;
      raw_->publish(out);
    }
  }

  void transmit(const Can & msg)
  {
    if (peer_ < 0 || msg.dlc != 8 || msg.is_rtr || msg.is_error || msg.is_extended ||
        (msg.id != 0x29a && msg.id != 0x29c)) return;
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    const auto age = now().nanoseconds() - stamp;
    if (stamp <= connected_ || age < 0 || age >= 40000000) return;
    const auto bytes = pack({msg.id, false, msg.data});
    size_t offset = 0;
    while (offset < bytes.size()) {
      const auto n = ::send(peer_, bytes.data() + offset, bytes.size() - offset, MSG_NOSIGNAL);
      if (n < 0 && errno == EINTR) continue;
      // A congested stream must not deliver old traction commands later.
      if (n <= 0) return disconnect();
      offset += static_cast<size_t>(n);
    }
  }

public:
  Bridge() : Node("can_connect")
  {
    const auto host = declare_parameter<std::string>("bind_ip", "0.0.0.0");
    const int port = declare_parameter<int>("port", 8001);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    if (port < 1 || port > 65535 ||
        ::inet_pton(AF_INET, host.c_str(), &address.sin_addr) != 1)
      throw std::invalid_argument("Invalid CAN TCP endpoint");
    address.sin_port = htons(port);
    raw_ = create_publisher<Can>("/can_box_raw", 100);
    if (declare_parameter("enable_tx", false)) {
      cmd_ = create_subscription<Can>("/can_box_cmd", 10, [this](const Can & m) {transmit(m);});
    }
    server_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    const int one = 1;
    if (server_ < 0 || ::setsockopt(server_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) < 0 ||
        ::bind(server_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0 ||
        ::listen(server_, 1) < 0) {
      const int error = errno;
      if (server_ >= 0) ::close(server_);
      throw std::system_error(error, std::generic_category(), "CAN TCP server");
    }
    RCLCPP_INFO(get_logger(), "CAN TCP %s:%d TX=%s", host.c_str(), port, cmd_ ? "on" : "off");
    timer_ = create_wall_timer(2ms, [this] {receive();});
  }

  ~Bridge() override
  {
    if (peer_ >= 0) ::close(peer_);
    if (server_ >= 0) ::close(server_);
  }
};
}  // namespace gateway

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<gateway::Bridge>());
  rclcpp::shutdown();
  return 0;
}
