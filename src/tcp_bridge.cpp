#include <laser_tcp_tunnel/tcp_bridge.h>

namespace laser_tcp_tunnel
{

TcpBridge::TcpBridge() : Node("tcp_bridge")
{
    struct sigaction sa{};
    sa.sa_handler = SIG_IGN;
    ::sigaction(SIGPIPE, &sa, nullptr);

    is_running_    = true;
    server_socket_ = -1;
    client_socket_ = -1;
    is_connected_  = false;
    next_id_       = 0;

    this->declare_parameter<int>("tcp_port", 8000);
    this->declare_parameter<bool>("discover_all", true);
    this->declare_parameter<std::vector<std::string>>("topic_names", std::vector<std::string>{});

    bool discover_all = this->get_parameter("discover_all").as_bool();

    if (discover_all) {
        discovery_timer_ = this->create_wall_timer(
            500ms, std::bind(&TcpBridge::discover_topics_callback, this));
    } else {
        auto names = this->get_parameter("topic_names").as_string_array();
        for (const auto& name : names) {
            known_topics_.insert(name);
            setup_topics(name);
        }
    }

    server_thread_ = std::thread(&TcpBridge::tcp_server_thread, this);

    RCLCPP_INFO(this->get_logger(), "Bridge TCP iniciado. Aguardando conexões...");
}

TcpBridge::~TcpBridge()
{
    is_running_ = false;
    is_connected_ = false;

    // Fecha os dois sockets para desbloquear accept() e send()
    if (client_socket_ >= 0) { ::shutdown(client_socket_, SHUT_RDWR); ::close(client_socket_); }
    if (server_socket_ >= 0) { ::shutdown(server_socket_, SHUT_RDWR); ::close(server_socket_); }

    if (server_thread_.joinable()) server_thread_.join();
}

// =====================================================================
// QoS MATCHING
// =====================================================================
rclcpp::QoS TcpBridge::qos_for_topic(const std::string& topic_name)
{
    auto pub_infos = this->get_publishers_info_by_topic(topic_name);

    if (pub_infos.empty()) {
        RCLCPP_WARN(this->get_logger(),
            "Info do publisher vazia para '%s'. Usando QoS permissivo (BestEffort+Volatile).",
            topic_name.c_str());
        return rclcpp::QoS(10).best_effort().durability_volatile();
    }

    bool   any_reliable  = false;
    bool   any_transient = false;
    size_t max_depth     = 10;

    for (const auto& info : pub_infos) {
        const auto& profile = info.qos_profile();
        if (profile.reliability() == rclcpp::ReliabilityPolicy::Reliable)   any_reliable  = true;
        if (profile.durability()  == rclcpp::DurabilityPolicy::TransientLocal) any_transient = true;
        if (profile.depth() > max_depth) max_depth = profile.depth();
    }

    rclcpp::QoS qos(max_depth);
    any_reliable  ? qos.reliable()        : qos.best_effort();
    any_transient ? qos.transient_local() : qos.durability_volatile();

    return qos;
}

// =====================================================================
// SETUP DE TÓPICOS
// =====================================================================
void TcpBridge::setup_topics(const std::string& name)
{
    auto topic_map = this->get_topic_names_and_types();
    auto it = topic_map.find(name);
    if (it != topic_map.end() && !it->second.empty()) {
        setup_generic_topic(name, it->second[0]);
    } else {
        pending_topics_.insert(name);
        if (!discovery_timer_) {
            discovery_timer_ = this->create_wall_timer(
                500ms, std::bind(&TcpBridge::pending_topics_callback, this));
        }
    }
}

void TcpBridge::pending_topics_callback()
{
    auto topic_map = this->get_topic_names_and_types();
    for (auto it = pending_topics_.begin(); it != pending_topics_.end(); ) {
        auto found = topic_map.find(*it);
        if (found != topic_map.end() && !found->second.empty()) {
            setup_generic_topic(*it, found->second[0]);
            it = pending_topics_.erase(it);
        } else {
            ++it;
        }
    }
    if (pending_topics_.empty() && discovery_timer_) {
        discovery_timer_->cancel();
    }
}

// =====================================================================
// DESCOBERTA DE TÓPICOS
// =====================================================================
void TcpBridge::discover_topics_callback()
{
    auto topic_map = this->get_topic_names_and_types();

    for (const auto& [name, types] : topic_map) {
        if (name == "/rosout" || name == "/parameter_events") continue;
        if (types.empty()) continue;

        {
            std::lock_guard<std::mutex> lock(map_mutex_);
            if (known_topics_.count(name) > 0) continue;
            known_topics_.insert(name);
        }

        const std::string& type = types[0];
        if (setup_generic_topic(name, type)) {
            RCLCPP_INFO(this->get_logger(),
                "Novo tópico descoberto: %s [%s]", name.c_str(), type.c_str());
        } else {
            std::lock_guard<std::mutex> lock(map_mutex_);
            known_topics_.erase(name);
            RCLCPP_WARN(this->get_logger(),
                "Não foi possível assinar %s [%s]", name.c_str(), type.c_str());
        }
    }
}

// =====================================================================
// SERVIDOR TCP — loop de accept com reset entre clientes
// =====================================================================
void TcpBridge::tcp_server_thread()
{
    int port = this->get_parameter("tcp_port").as_int();

    server_socket_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (server_socket_ < 0) {
        RCLCPP_FATAL(this->get_logger(), "Falha ao criar socket do servidor: %s", strerror(errno));
        return;
    }

    int opt = 1;
    ::setsockopt(server_socket_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    ::setsockopt(server_socket_, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));

    struct sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons(port);

    if (::bind(server_socket_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        RCLCPP_FATAL(this->get_logger(), "Falha ao fazer bind na porta %d: %s", port, strerror(errno));
        return;
    }
    ::listen(server_socket_, 1);

    while (is_running_) {
        RCLCPP_INFO(this->get_logger(), "Aguardando receptor na porta %d...", port);

        struct sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int new_sock = ::accept(server_socket_, (struct sockaddr*)&client_addr, &client_len);

        if (new_sock < 0) {
            if (is_running_) {
                RCLCPP_ERROR(this->get_logger(), "accept() falhou: %s", strerror(errno));
                std::this_thread::sleep_for(200ms);
            }
            continue;
        }

        int flag = 1;
        ::setsockopt(new_sock, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));

        // Keepalive para detectar cliente morto rapidamente
        ::setsockopt(new_sock, SOL_SOCKET, SO_KEEPALIVE, &flag, sizeof(flag));
        int keepidle = 5, keepintvl = 2, keepcnt = 3;
        ::setsockopt(new_sock, IPPROTO_TCP, TCP_KEEPIDLE,  &keepidle,  sizeof(keepidle));
        ::setsockopt(new_sock, IPPROTO_TCP, TCP_KEEPINTVL, &keepintvl, sizeof(keepintvl));
        ::setsockopt(new_sock, IPPROTO_TCP, TCP_KEEPCNT,   &keepcnt,   sizeof(keepcnt));

        int sndbuf = 1 << 20; // 1 MB
        ::setsockopt(new_sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

        char ip_str[INET_ADDRSTRLEN];
        ::inet_ntop(AF_INET, &client_addr.sin_addr, ip_str, sizeof(ip_str));
        RCLCPP_INFO(this->get_logger(), "Receptor conectado: %s", ip_str);

        {
            std::lock_guard<std::mutex> lock(map_mutex_);
            topic_to_id_.clear();
            next_id_ = 0;
        }

        client_socket_.store(new_sock, std::memory_order_release);
        is_connected_.store(true, std::memory_order_release);

        RCLCPP_INFO(this->get_logger(),
            "Pronto. %zu subscriber(s) ativos vão re-registrar ao enviar o próximo dado.",
            generic_subs_.size());

        // Aguarda a desconexão (sinalizada pelos callbacks de envio via is_connected_)
    char dummy_buffer[1];
    while (is_running_ && is_connected_.load(std::memory_order_acquire)) {
        ssize_t res = ::recv(new_sock, dummy_buffer, sizeof(dummy_buffer), MSG_PEEK);
        if (res <= 0) {
            // Se res == 0, o cliente desconectou limpo. Se < 0, erro de socket.
            is_connected_.store(false, std::memory_order_release);
        } else {
            ::recv(new_sock, dummy_buffer, sizeof(dummy_buffer), 0);
        }
    }

        // Fecha o socket do cliente de forma segura
        int old_sock = client_socket_.exchange(-1, std::memory_order_acq_rel);
        if (old_sock >= 0) {
            ::shutdown(old_sock, SHUT_RDWR);
            ::close(old_sock);
        }

        RCLCPP_WARN(this->get_logger(), "Receptor desconectado. Aguardando novo cliente...");
    }
}

// =====================================================================
// REGISTRO DE TÓPICO
// =====================================================================
bool TcpBridge::setup_generic_topic(const std::string& topic_name, const std::string& topic_type)
{
    rclcpp::QoS qos = qos_for_topic(topic_name);

    const char* rel_str = (qos.reliability() == rclcpp::ReliabilityPolicy::Reliable)
                          ? "RELIABLE" : "BEST_EFFORT";
    const char* dur_str = (qos.durability() == rclcpp::DurabilityPolicy::TransientLocal)
                          ? "TRANSIENT_LOCAL" : "VOLATILE";

    RCLCPP_INFO(this->get_logger(),
        "Subscriber: %s | %s / %s / depth=%zu",
        topic_name.c_str(), rel_str, dur_str, qos.depth());

    try {
        auto sub = this->create_generic_subscription(
            topic_name,
            topic_type,
            qos,
            [this, topic_name, topic_type](std::shared_ptr<rclcpp::SerializedMessage> msg) {
                this->generic_send_callback(msg, topic_name, topic_type);
            }
        );
        std::lock_guard<std::mutex> lock(map_mutex_);
        generic_subs_.push_back(std::move(sub));
        return true;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(),
            "Falha ao criar subscriber para %s: %s", topic_name.c_str(), e.what());
        return false;
    }
}

// =====================================================================
// CALLBACK DE ENVIO 
// =====================================================================
void TcpBridge::generic_send_callback(
    std::shared_ptr<rclcpp::SerializedMessage> msg,
    const std::string& topic_name,
    const std::string& topic_type)
{
    if (!is_connected_.load(std::memory_order_acquire)) return;

    int sock = client_socket_.load(std::memory_order_acquire);
    if (sock < 0) return;

    std::lock_guard<std::mutex> lock(socket_write_mutex_);

    uint16_t topic_id;
    bool needs_registration = false;
    uint8_t  qos_flags = 0;
    uint32_t qos_depth = 10;

    {
        std::lock_guard<std::mutex> lock(map_mutex_);

        auto it = topic_to_id_.find(topic_name);
        if (it == topic_to_id_.end()) {
            topic_id            = next_id_++;
            topic_to_id_[topic_name] = topic_id;
            needs_registration  = true;

            auto pub_infos = this->get_publishers_info_by_topic(topic_name);
            if (!pub_infos.empty()) {
                const auto& profile = pub_infos[0].qos_profile();
                if (profile.reliability() == rclcpp::ReliabilityPolicy::Reliable)
                    qos_flags |= QosFlags::RELIABLE;
                if (profile.durability() == rclcpp::DurabilityPolicy::TransientLocal)
                    qos_flags |= QosFlags::TRANSIENT_LOCAL;
                if (profile.depth() > qos_depth)
                    qos_depth = static_cast<uint32_t>(profile.depth());
            }
        } else {
            topic_id = it->second;
        }
    }

    // ── Pacote de registro —
    if (needs_registration) {
        BaseHeader       base_hdr{ PacketType::REGISTRATION, topic_id };
        RegistrationHeader reg_hdr{};
        reg_hdr.name_length = static_cast<uint32_t>(topic_name.size());
        reg_hdr.type_length = static_cast<uint32_t>(topic_type.size());
        reg_hdr.qos_flags   = qos_flags;
        reg_hdr.qos_depth   = qos_depth;

        struct iovec iov[4];
        iov[0] = { &base_hdr,                          sizeof(base_hdr) };
        iov[1] = { &reg_hdr,                           sizeof(reg_hdr)  };
        iov[2] = { const_cast<char*>(topic_name.data()), topic_name.size() };
        iov[3] = { const_cast<char*>(topic_type.data()), topic_type.size() };

        if (!writev_all(sock, iov, 4)) {
            RCLCPP_ERROR(this->get_logger(), "Falha ao enviar registro de '%s'.", topic_name.c_str());
            is_connected_.store(false, std::memory_order_release);
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Registrado: '%s' → ID %d", topic_name.c_str(), topic_id);
    }

    const uint8_t* raw_buf = msg->get_rcl_serialized_message().buffer;
    size_t         raw_len = msg->size();

    // ── Tenta compressão ZSTD ────────────────────────────────────────
    if (raw_len >= COMPRESSION_THRESHOLD) {
        size_t bound = ZSTD_compressBound(raw_len);
        std::vector<uint8_t> compressed(bound);

        size_t compressed_len = ZSTD_compress(
            compressed.data(), bound,
            raw_buf, raw_len,
            COMPRESSION_LEVEL
        );

        if (!ZSTD_isError(compressed_len) && compressed_len < raw_len * 0.85) {
            BaseHeader           base_hdr{ PacketType::DATA_COMPRESSED, topic_id };
            CompressedDataHeader data_hdr{
                static_cast<uint32_t>(compressed_len),
                static_cast<uint32_t>(raw_len)
            };

            struct iovec iov[3];
            iov[0] = { &base_hdr,          sizeof(base_hdr) };
            iov[1] = { &data_hdr,          sizeof(data_hdr) };
            iov[2] = { compressed.data(),  compressed_len   };

            if (!writev_all(sock, iov, 3)) {
                RCLCPP_ERROR(this->get_logger(), "Falha ao enviar dados comprimidos de '%s'.", topic_name.c_str());
                is_connected_.store(false, std::memory_order_release);
            }
            return;
        }
    }

    // ── Dados sem compressão ─────────────────────────────────────────
    BaseHeader base_hdr{ PacketType::DATA, topic_id };
    DataHeader data_hdr{ static_cast<uint32_t>(raw_len) };

    struct iovec iov[3];
    iov[0] = { &base_hdr,                     sizeof(base_hdr) };
    iov[1] = { &data_hdr,                     sizeof(data_hdr) };
    iov[2] = { const_cast<uint8_t*>(raw_buf), raw_len          };

    if (!writev_all(sock, iov, 3)) {
        RCLCPP_ERROR(this->get_logger(), "Falha ao enviar dados de '%s'. Desconectando...", topic_name.c_str());
        is_connected_.store(false, std::memory_order_release);
    }
}

// =====================================================================
// PRIMITIVAS DE ENVIO
// =====================================================================
bool TcpBridge::send_all(int sock, const void* buf, size_t len)
{
    const char* ptr       = static_cast<const char*>(buf);
    size_t      remaining = len;
    while (remaining > 0) {
        ssize_t sent = ::send(sock, ptr, remaining, MSG_NOSIGNAL);
        if (sent <= 0) return false;
        ptr       += sent;
        remaining -= sent;
    }
    return true;
}

bool TcpBridge::writev_all(int sock, struct iovec* iov, int iovcnt)
{
    while (iovcnt > 0) {
        struct msghdr msg{};
        msg.msg_iov    = iov;
        msg.msg_iovlen = static_cast<size_t>(iovcnt);

        ssize_t sent = ::sendmsg(sock, &msg, MSG_NOSIGNAL);
        if (sent < 0) {
            if (errno == EINTR) continue;
            return false;   // EPIPE, ECONNRESET, etc. — retorna false, não morre
        }

        // Caso comum: tudo foi enviado de uma vez
        size_t total = 0;
        for (int i = 0; i < iovcnt; i++) total += iov[i].iov_len;
        if (static_cast<size_t>(sent) == total) return true;

        // Caso raro: envio parcial — avança os iovecs e repete
        size_t remaining = static_cast<size_t>(sent);
        while (remaining > 0 && iovcnt > 0) {
            if (remaining >= iov[0].iov_len) {
                remaining -= iov[0].iov_len;
                iov++;
                iovcnt--;
            } else {
                iov[0].iov_base = static_cast<char*>(iov[0].iov_base) + remaining;
                iov[0].iov_len -= remaining;
                remaining = 0;
            }
        }
    }
    return true;
}

} // namespace laser_tcp_tunnel
