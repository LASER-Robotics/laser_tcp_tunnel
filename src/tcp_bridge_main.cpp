#include <laser_tcp_tunnel/tcp_bridge.h>

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<laser_tcp_tunnel::TcpBridge>());
  rclcpp::shutdown();
  return 0;
}
