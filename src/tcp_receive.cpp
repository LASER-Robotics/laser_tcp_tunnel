#include <laser_tcp_tunnel/tcp_receive.h>
#include <mutex>

namespace laser_tcp_tunnel
{

TcpReceive::TcpReceive() : Node("tcp_receive")
{
    this->declare_parameter<std::string>("tcp_ip",   "150.165.167.106");
    this->declare_parameter<int>        ("tcp_port", 8000);

    is_running_    = true;
    client_socket_ = -1;

    tcp_thread_ = std::thread(&TcpReceive::tcp_client_thread, this);
}

TcpReceive::~TcpReceive()
{
    is_running_ = false;

    int sock = client_socket_.exchange(-1, std::memory_order_acq_rel);
    if (sock >= 0) {
        ::shutdown(sock, SHUT_RDWR);
        ::close(sock);
    }

    if (tcp_thread_.joinable()) tcp_thread_.join();
}

// =====================================================================
// THREAD CLIENTE TCP 
// =====================================================================
void TcpReceive::tcp_client_thread()
{
    std::string ip   = this->get_parameter("tcp_ip").as_string();
    int         port = this->get_parameter("tcp_port").as_int();

    while (is_running_) {
        int sock = ::socket(AF_INET, SOCK_STREAM, 0);
        if (sock < 0) {
            RCLCPP_ERROR(this->get_logger(), "Falha ao criar socket: %s", strerror(errno));
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }

        struct sockaddr_in serv_addr{};
        serv_addr.sin_family = AF_INET;
        serv_addr.sin_port   = htons(port);
        if (::inet_pton(AF_INET, ip.c_str(), &serv_addr.sin_addr) <= 0) {
            RCLCPP_FATAL(this->get_logger(), "IP inválido: %s", ip.c_str());
            ::close(sock);
            return;
        }

        // Timeout de conexão 
        struct timeval tv{ 3, 0 };
        ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        RCLCPP_INFO(this->get_logger(), "Tentando conectar ao Bridge em %s:%d...", ip.c_str(), port);

        if (::connect(sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) != 0) {
            ::close(sock);
            if (is_running_)
                std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }

        RCLCPP_INFO(this->get_logger(), "Conectado ao Bridge! Aguardando dados...");

        int flag = 1;
        ::setsockopt(sock, IPPROTO_TCP, TCP_NODELAY,    &flag,    sizeof(flag));
        ::setsockopt(sock, SOL_SOCKET,  SO_KEEPALIVE,   &flag,    sizeof(flag));

        // Keepalive agressivo para detectar queda do bridge 
        int keepidle = 5, keepintvl = 2, keepcnt = 3;
        ::setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE,   &keepidle,  sizeof(keepidle));
        ::setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL,  &keepintvl, sizeof(keepintvl));
        ::setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT,    &keepcnt,   sizeof(keepcnt));

        int rcvbuf = 1 << 20; // 1 MB
        ::setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

        // Timeout de recepção — detecta queda mas não drena CPU
        struct timeval rtv{ 1, 0 };
        ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));

        // Limpa state ANTES de expor o socket
        {
            std::lock_guard<std::mutex> lock(pub_mutex_);
            publishers_.clear();
        }
        client_socket_.store(sock, std::memory_order_release);

        receive_loop(sock);

        // Cleanup após desconexão
        int old = client_socket_.exchange(-1, std::memory_order_acq_rel);
        if (old >= 0) {
            ::shutdown(old, SHUT_RDWR);
            ::close(old);
        }

        if (is_running_) {
            RCLCPP_WARN(this->get_logger(), "Conexão perdida. Reconectando em 1s...");
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }
}

// =====================================================================
// RECEPÇÃO — loop de recv 
// =====================================================================
bool TcpReceive::receive_data(int sock, uint8_t* buffer, size_t length)
{
    size_t received = 0;
    while (received < length) {
        if (!is_running_) return false;

        ssize_t res = ::recv(sock, buffer + received, length - received, 0);
        if (res > 0) {
            received += static_cast<size_t>(res);
        } else if (res == 0) {
            // Conexão fechada pelo peer (FIN)
            return false;
        } else {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // Timeout de recepção — verifica se ainda deve rodar e tenta de novo
                continue;
            }
            if (errno == EINTR) continue;
            RCLCPP_DEBUG(this->get_logger(), "recv() erro: %s", strerror(errno));
            return false;
        }
    }
    return true;
}

// =====================================================================
// LOOP PRINCIPAL DE RECEPÇÃO
// =====================================================================
void TcpReceive::receive_loop(int sock)
{
    // Isso evita o jitter (picos de latência) causado por malloc/free constantes.
    rclcpp::SerializedMessage serialized_msg;
    std::vector<uint8_t> compressed_buffer;

    while (is_running_) {
        BaseHeader base_hdr;
        if (!receive_data(sock, reinterpret_cast<uint8_t*>(&base_hdr), sizeof(BaseHeader))) {
            if (is_running_) RCLCPP_ERROR(this->get_logger(), "Conexão encerrada durante leitura do cabeçalho base.");
            break;
        }

        // TRATAMENTO DE REGISTRO
        if (base_hdr.type == PacketType::REGISTRATION) {
            RegistrationHeader reg_hdr;
            if (!receive_data(sock, reinterpret_cast<uint8_t*>(&reg_hdr), sizeof(RegistrationHeader))) break;

            std::string topic_name(reg_hdr.name_length, '\0');
            if (!receive_data(sock, reinterpret_cast<uint8_t*>(topic_name.data()), reg_hdr.name_length)) break;

            std::string topic_type(reg_hdr.type_length, '\0');
            if (!receive_data(sock, reinterpret_cast<uint8_t*>(topic_type.data()), reg_hdr.type_length)) break;

            handle_registration(base_hdr.topic_id, topic_name, topic_type, reg_hdr);
        }

        // TRATAMENTO DE DADOS BRUTOS (Foco em Latência)
        else if (base_hdr.type == PacketType::DATA) {
            DataHeader data_hdr;
            if (!receive_data(sock, reinterpret_cast<uint8_t*>(&data_hdr), sizeof(DataHeader))) break;

            // Aloca apenas se o novo dado for maior que a capacidade atual do buffer
            serialized_msg.reserve(data_hdr.payload_length);
            auto& rcl_msg = serialized_msg.get_rcl_serialized_message();

            if (!rcl_msg.buffer) {
                RCLCPP_ERROR(this->get_logger(), "Falha crítica de alocação de buffer interna do ROS2.");
                break;
            }

            if (!receive_data(sock, rcl_msg.buffer, data_hdr.payload_length)) break;
            rcl_msg.buffer_length = data_hdr.payload_length;

            handle_data(base_hdr.topic_id, serialized_msg);
        }

        // TRATAMENTO DE DADOS COMPACTADOS
        else if (base_hdr.type == PacketType::DATA_COMPRESSED) {
            CompressedDataHeader data_hdr;
            if (!receive_data(sock, reinterpret_cast<uint8_t*>(&data_hdr), sizeof(CompressedDataHeader))) break;

            // Reutiliza o buffer de bytes comprimidos
            if (compressed_buffer.size() < data_hdr.payload_length) {
                compressed_buffer.resize(data_hdr.payload_length);
            }

            if (!receive_data(sock, compressed_buffer.data(), data_hdr.payload_length)) break;

            // Prepara o buffer de saída do ROS2 reutilizando a memória antiga
            serialized_msg.reserve(data_hdr.original_length);
            auto& rcl_msg = serialized_msg.get_rcl_serialized_message();

            if (!rcl_msg.buffer) break;

            size_t result = ZSTD_decompress(
                rcl_msg.buffer,       data_hdr.original_length,
                compressed_buffer.data(), data_hdr.payload_length
            );

            if (ZSTD_isError(result)) {
                RCLCPP_ERROR(this->get_logger(), "Falha na descompressão ZSTD: %s", ZSTD_getErrorName(result));
                break;
            }

            rcl_msg.buffer_length = result;
            handle_data(base_hdr.topic_id, serialized_msg);
        }

        // PROTOCOLO CORROMPIDO
        else {
            RCLCPP_ERROR(this->get_logger(),
                "Tipo de pacote desconhecido: 0x%02X — Dessincronização de stream TCP. Desconectando.",
                static_cast<uint8_t>(base_hdr.type));
            break;
        }
    }
}

// =====================================================================
// QoS — heurística com base nos flags enviados pelo bridge
// =====================================================================
rclcpp::QoS TcpReceive::qos_from_registration(
    const std::string& topic_name,
    const RegistrationHeader& reg_hdr)
{
    size_t depth = (reg_hdr.qos_depth > 0) ? reg_hdr.qos_depth : 10;
    rclcpp::QoS qos(depth);

    if (reg_hdr.qos_flags == 0) {
        // Bridge não conseguiu detectar o QoS a tempo — aplica heurística
        if (topic_name.find("fmu") != std::string::npos) {
            qos.best_effort().durability_volatile();
        } else {
            qos.reliable().durability_volatile();
        }
        RCLCPP_WARN(this->get_logger(),
            "Flags de QoS zeradas para '%s'. Aplicando heurística.", topic_name.c_str());
        return qos;
    }

    (reg_hdr.qos_flags & QosFlags::RELIABLE)      ? qos.reliable()        : qos.best_effort();
    (reg_hdr.qos_flags & QosFlags::TRANSIENT_LOCAL)? qos.transient_local() : qos.durability_volatile();

    return qos;
}

// =====================================================================
// CRIAÇÃO DE PUBLISHER 
// =====================================================================
void TcpReceive::handle_registration(
    uint16_t topic_id,
    const std::string& topic_name,
    const std::string& topic_type,
    const RegistrationHeader& reg_hdr)
{
    rclcpp::QoS qos = qos_from_registration(topic_name, reg_hdr);

    const char* rel_str = (qos.reliability() == rclcpp::ReliabilityPolicy::Reliable)
                          ? "RELIABLE" : "BEST_EFFORT";
    const char* dur_str = (qos.durability() == rclcpp::DurabilityPolicy::TransientLocal)
                          ? "TRANSIENT_LOCAL" : "VOLATILE";

    std::lock_guard<std::mutex> lock(pub_mutex_);

    if (topic_id >= publishers_.size()) {
        publishers_.resize(topic_id + 1, nullptr);
    }

    // Evita recriar um publisher que já existe para este ID
    if (publishers_[topic_id] != nullptr) {
        RCLCPP_DEBUG(this->get_logger(),
            "ID %d ('%s') já registrado — ignorando re-registro.", topic_id, topic_name.c_str());
        return;
    }

    try {
        publishers_[topic_id] = this->create_generic_publisher(topic_name, topic_type, qos);
        RCLCPP_INFO(this->get_logger(),
            "Publisher ID %d → %s [%s] | %s / %s / depth=%zu",
            topic_id, topic_name.c_str(), topic_type.c_str(),
            rel_str, dur_str, qos.depth());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(),
            "Falha ao criar publisher para '%s': %s", topic_name.c_str(), e.what());
    }
}

// =====================================================================
// PUBLICAÇÃO 
// =====================================================================
void TcpReceive::handle_data(uint16_t topic_id, const rclcpp::SerializedMessage& payload)
{
    std::lock_guard<std::mutex> lock(pub_mutex_);

    if (topic_id < publishers_.size() && publishers_[topic_id] != nullptr) {
        publishers_[topic_id]->publish(payload);
    } else {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Dados para ID %d sem publisher registrado — aguardando registro.", topic_id);
    }
}

} // namespace laser_tcp_tunnel
