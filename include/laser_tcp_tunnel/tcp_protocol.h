#ifndef TCP_PROTOCOL_H
#define TCP_PROTOCOL_H

#include <cstdint>

namespace QosFlags {
    constexpr uint8_t RELIABLE        = 0x01;
    constexpr uint8_t TRANSIENT_LOCAL = 0x02;
}

enum class PacketType : uint8_t {
    REGISTRATION    = 0x01,
    DATA            = 0x02,
    DATA_COMPRESSED = 0x03
};

#pragma pack(push, 1)

struct BaseHeader {
    PacketType type;
    uint16_t topic_id;
};

struct RegistrationHeader {
    uint32_t name_length;
    uint32_t type_length;
    uint8_t  qos_flags;
    uint8_t  _pad[3];
    uint32_t qos_depth;
};

struct DataHeader {
    uint32_t payload_length;
};

struct CompressedDataHeader {
    uint32_t payload_length;
    uint32_t original_length;
};

#pragma pack(pop)

#endif // TCP_PROTOCOL_H
