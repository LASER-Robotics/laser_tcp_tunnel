#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <mutex>
#include <atomic>
#include <unordered_map>
#include <unordered_set>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <zstd.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/serialized_message.hpp>
#include <laser_tcp_tunnel/tcp_protocol.h>
#include <mutex>
#include <sys/uio.h>    // writev
#include <arpa/inet.h>  // inet_ntop

#ifndef COMPRESSION_THRESHOLD
static constexpr size_t COMPRESSION_THRESHOLD = 1024;   // bytes mínimos para tentar compressão
#endif
#ifndef COMPRESSION_LEVEL
static constexpr int    COMPRESSION_LEVEL     = 1;     // nível ZSTD (1 = mais rápido)
#endif

using namespace std::placeholders;
using namespace std::chrono_literals;

namespace laser_tcp_tunnel
{

class TcpBridge : public rclcpp::Node
{
public:
    TcpBridge();
    ~TcpBridge();

private:
    std::atomic<bool> is_running_;
    std::atomic<bool> is_connected_;
    std::atomic<int> client_socket_;
    int server_socket_;

    std::mutex map_mutex_;
    std::mutex socket_write_mutex_;
    std::thread server_thread_;
    rclcpp::TimerBase::SharedPtr discovery_timer_;
 
    std::unordered_map<std::string, uint16_t> topic_to_id_;
    std::set<std::string> known_topics_;
    std::set<std::string> pending_topics_;
    std::vector<std::shared_ptr<rclcpp::GenericSubscription>> generic_subs_;
    uint16_t next_id_;

// Métodos privados:
    rclcpp::QoS qos_for_topic(const std::string&);
    void setup_topics(const std::string&);
    void pending_topics_callback();
    void discover_topics_callback();
    void tcp_server_thread();
    bool setup_generic_topic(const std::string&, const std::string&);
    void generic_send_callback(std::shared_ptr<rclcpp::SerializedMessage>, const std::string&, const std::string&);
    bool send_all(int sock, const void* buf, size_t len);
    bool writev_all(int sock, struct iovec* iov, int iovcnt);
};

} // namespace laser_tcp_tunnel
