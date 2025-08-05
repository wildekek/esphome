#pragma once

#include "esphome/core/component.h"
#include "esphome/components/packet_transport/packet_transport.h"
#include "esphome/components/canbus/canbus.h"
#include "esphome/core/helpers.h"
#include <vector>

namespace esphome {
namespace canbus {

/**
 * A transport protocol for sending and receiving packets over a CAN bus connection.
 * Uses extended CAN IDs to encode fragment information directly in the CAN ID.
 *
 * Extended CAN ID Layout (29-bit):
 * Bits 28-20 (9 bits): Base Transport ID (up to 512 unique transports)
 * Bits 19-12 (8 bits): Fragment Sequence Number (up to 256 fragments)
 * Bits 11-8  (4 bits): Packet Type & Flags
 *   - Bit 11: START flag (first fragment)
 *   - Bit 10: END flag (last fragment)
 *   - Bit 9:  SINGLE flag (single-frame packet)
 *   - Bit 8:  Reserved for future use
 * Bits 7-0   (8 bits): Session/Rolling ID (for packet grouping)
 */
static const uint16_t MAX_PACKET_SIZE = 2048;             // With 256 fragments * 8 bytes each
static const uint8_t CAN_DATA_SIZE = 8;                   // Standard CAN frame data size
static const uint8_t MAX_DATA_PER_FRAME = CAN_DATA_SIZE;  // Full 8 bytes available

// Extended CAN ID bit masks
static const uint32_t BASE_ID_MASK = 0x1FF00000;       // Bits 28-20
static const uint32_t FRAGMENT_SEQ_MASK = 0x000FF000;  // Bits 19-12
static const uint32_t FLAGS_MASK = 0x00000F00;         // Bits 11-8
static const uint32_t SESSION_ID_MASK = 0x000000FF;    // Bits 7-0

// Bit positions for CAN ID encoding
static const uint8_t BASE_ID_SHIFT = 20;
static const uint8_t FRAGMENT_SEQ_SHIFT = 12;
static const uint8_t FLAGS_SHIFT = 8;
static const uint8_t SESSION_ID_SHIFT = 0;

// Fragment flags (in CAN ID bits 11-8)
static const uint32_t FLAG_START = 0x800;     // Bit 11
static const uint32_t FLAG_END = 0x400;       // Bit 10
static const uint32_t FLAG_SINGLE = 0x200;    // Bit 9
static const uint32_t FLAG_RESERVED = 0x100;  // Bit 8

class CanbusTransport : public packet_transport::PacketTransport, public Parented<Canbus> {
 public:
  void setup() override;
  void loop() override;
  void update() override;
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }

  void set_canbus(Canbus *canbus) { this->set_parent(canbus); }
  void set_can_id(uint32_t can_id) {
    // For extended IDs, extract the base transport ID (upper 9 bits)
    // For standard IDs, use the full ID as base transport ID
    if (can_id > 0x7FF) {
      this->use_extended_id_ = true;
      this->base_transport_id_ = (can_id >> BASE_ID_SHIFT) & 0x1FF;
    } else {
      this->use_extended_id_ = false;
      this->base_transport_id_ = can_id & 0x1FF;  // Use lower 9 bits
    }
  }
  void set_use_extended_id(bool use_extended_id) { this->use_extended_id_ = use_extended_id; }

 protected:
  void send_packet(const std::vector<uint8_t> &buf) const override;
  size_t get_max_packet_size() override { return MAX_PACKET_SIZE; }
  bool should_send() override { return true; }

  void can_message_received_(uint32_t can_id, bool extended_id, bool rtr, const std::vector<uint8_t> &data);
  void process_fragment_(uint32_t can_id, const std::vector<uint8_t> &data);
  void send_fragment_(const std::vector<uint8_t> &packet, uint8_t seq_num, uint32_t flags) const;

  // Extended CAN ID encoding/decoding helpers
  uint32_t encode_fragment_id_(uint8_t seq_num, uint32_t flags, uint8_t session_id) const;
  bool decode_fragment_id_(uint32_t can_id, uint8_t &seq_num, uint32_t &flags, uint8_t &session_id) const;
  bool is_transport_id_(uint32_t can_id) const;

  uint32_t base_transport_id_{0};  // 9-bit base transport ID (bits 28-20)
  bool use_extended_id_{false};
  uint8_t current_session_id_{0};  // Rolling session ID

  // Receive buffer for packet reassembly
  std::vector<uint8_t> receive_buffer_{};
  uint8_t expected_seq_num_{0};
  uint8_t current_rx_session_id_{0};
  bool receiving_packet_{false};
};

}  // namespace canbus
}  // namespace esphome
