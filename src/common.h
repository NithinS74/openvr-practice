#pragma once

#include <stdint.h>

// Common header for all packets
enum PacketType : uint8_t {
    PACKET_HANDSHAKE_REQ = 0x01,  // ESP32 -> PC: Announce found trackers
    PACKET_HANDSHAKE_ACK = 0x02,  // PC -> ESP32: Acknowledge and approve trackers
    PACKET_IMU_DATA      = 0x03,  // ESP32 -> PC: Continuous high-frequency orientations
    PACKET_HEARTBEAT     = 0x04   // Bidirectional: Keep-alive
};

#pragma pack(push, 1)

// 1. Handshake Request (ESP32 -> PC)
struct HandshakeReqPacket {
    uint8_t packet_type;           // 0x01
    uint8_t active_tracker_count;  // E.g., 5
    uint8_t active_tracker_ids[8]; // Array of found channel IDs
};

// 2. Handshake Acknowledgment (PC -> ESP32)
struct HandshakeAckPacket {
    uint8_t packet_type;           // 0x02
    uint8_t status;                // 0x00 = OK, 0x01 = Error
};

// 3. IMU Data Packet (ESP32 -> PC)
struct IMUPacket {
    uint8_t packet_type;           // 0x03
    uint8_t imu_id;                // Channel ID (0 to 9)
    float w;
    float x;
    float y;
    float z;
    float ax;
    float ay;
    float az;
};

#pragma pack(pop)

static_assert(sizeof(HandshakeReqPacket) == 10,
              "HandshakeReqPacket wire size must remain 10 bytes");
static_assert(sizeof(HandshakeAckPacket) == 2,
              "HandshakeAckPacket wire size must remain 2 bytes");
static_assert(sizeof(IMUPacket) == 30,
              "IMUPacket wire size must remain 30 bytes");
