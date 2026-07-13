#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <cstring>
#include <zstd.h>
#include <vector>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/serialized_message.hpp>
#include <laser_tcp_tunnel/tcp_protocol.h>

using namespace std::placeholders;
using namespace std::chrono_literals;

namespace laser_tcp_tunnel
{

class TcpReceive : public rclcpp::Node
{
public:
    TcpReceive();
    ~TcpReceive();

private:
    std::atomic<bool>  is_running_;
    std::atomic<int>   client_socket_;
    std::mutex         pub_mutex_; 
    std::thread        tcp_thread_;

    std::vector<std::shared_ptr<rclcpp::GenericPublisher>> publishers_;
 
// Métodos privados:
    void tcp_client_thread();
    bool receive_data(int sock, uint8_t* buffer, size_t length);  
    void receive_loop(int sock); 
    rclcpp::QoS qos_from_registration(const std::string&, const RegistrationHeader&);
    void handle_registration(uint16_t, const std::string&, const std::string&, const RegistrationHeader&);
    void handle_data(uint16_t, const rclcpp::SerializedMessage&);
};

}
