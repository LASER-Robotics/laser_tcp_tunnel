#include <laser_tcp_tunnel/tcp_receive.h>

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<laser_tcp_tunnel::TcpReceive>());
  rclcpp::shutdown();
  return 0;
}

