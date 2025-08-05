#include "canbus_transport.h"
#include "esphome/core/log.h"

#ifdef USE_ESP32
#include "esp_random.h"
#include "esp_heap_caps.h"
#endif

namespace esphome {
namespace canbus {

static const char *const TAG = "canbus_transport";

void CanbusTransport::setup() {
  ESP_LOGCONFIG(TAG, "Setting up CANBus Transport...");
  ESP_LOGCONFIG(TAG, "  Base Transport ID: 0x%03X", this->base_transport_id_);
  ESP_LOGCONFIG(TAG, "  Use Extended IDs: %s", YESNO(this->use_extended_id_));
  // Initialize session ID
#ifdef USE_ESP32
  this->current_session_id_ = esp_random() & 0xFF;
#else
  this->current_session_id_ = rand() & 0xFF;
#endif

  // Register callback to receive CAN messages
  auto *parent = this->get_parent();
  if (parent == nullptr) {
    ESP_LOGE(TAG, "Parent canbus component is null!");
    this->mark_failed();
    return;
  }

  parent->add_callback([this](uint32_t can_id, bool extended_id, bool rtr, const std::vector<uint8_t> &data) {
    if (extended_id == this->use_extended_id_ && !rtr && this->is_transport_id_(can_id)) {
      this->can_message_received_(can_id, extended_id, rtr, data);
    }
  });
}

void CanbusTransport::loop() {
  // Parent loop handles polling and data processing
  packet_transport::PacketTransport::loop();
}

void CanbusTransport::update() {
  // Parent update handles periodic sending
  packet_transport::PacketTransport::update();
}

void CanbusTransport::send_packet(const std::vector<uint8_t> &buf) const {
  if (buf.empty()) {
    return;
  }

  // Increment session ID for each packet
  const_cast<CanbusTransport *>(this)->current_session_id_ = (this->current_session_id_ + 1) & 0xFF;

  if (buf.size() <= MAX_DATA_PER_FRAME) {
    // Single frame packet
    this->send_fragment_(buf, 0, FLAG_SINGLE);
  } else {
    // Multi-frame packet - fragment it
    size_t offset = 0;
    uint8_t seq_num = 0;

    while (offset < buf.size()) {
      size_t chunk_size = std::min(static_cast<size_t>(MAX_DATA_PER_FRAME), buf.size() - offset);

      uint32_t flags = 0;
      if (offset == 0)
        flags |= FLAG_START;
      if (offset + chunk_size >= buf.size())
        flags |= FLAG_END;

      std::vector<uint8_t> chunk(buf.begin() + offset, buf.begin() + offset + chunk_size);
      this->send_fragment_(chunk, seq_num, flags);

      offset += chunk_size;
      seq_num++;
    }
  }
}

void CanbusTransport::send_fragment_(const std::vector<uint8_t> &packet, uint8_t seq_num, uint32_t flags) const {
  // Encode fragment information into the CAN ID
  uint32_t fragment_can_id = this->encode_fragment_id_(seq_num, flags, this->current_session_id_);

  // Send the packet data directly (no header bytes needed)
  this->get_parent()->send_data(fragment_can_id, this->use_extended_id_, false, packet);
}

void CanbusTransport::can_message_received_(uint32_t can_id, bool extended_id, bool rtr,
                                            const std::vector<uint8_t> &data) {
  if (data.empty()) {
    ESP_LOGW(TAG, "Received empty CAN frame");
    return;
  }

  this->process_fragment_(can_id, data);
}

void CanbusTransport::process_fragment_(uint32_t can_id, const std::vector<uint8_t> &data) {
  uint8_t seq_num;
  uint32_t flags;
  uint8_t session_id;

  // Decode fragment information from CAN ID
  if (!this->decode_fragment_id_(can_id, seq_num, flags, session_id)) {
    ESP_LOGW(TAG, "Failed to decode fragment CAN ID: 0x%08X", can_id);
    return;
  }

  if (flags & FLAG_SINGLE) {
    // Single frame packet - process immediately
    this->process_(data);
    return;
  }

  if (flags & FLAG_START) {
    // Start of new packet
    this->receive_buffer_.clear();
    this->expected_seq_num_ = 0;
    this->current_rx_session_id_ = session_id;
    this->receiving_packet_ = true;
  }

  if (!this->receiving_packet_) {
    ESP_LOGW(TAG, "Received fragment without start frame (seq: %d, session: %d)", seq_num, session_id);
    return;
  }

  // Check session ID matches current packet
  if (session_id != this->current_rx_session_id_) {
    ESP_LOGW(TAG, "Session ID mismatch: expected %d, got %d", this->current_rx_session_id_, session_id);
    this->receiving_packet_ = false;
    return;
  }

  if (seq_num != this->expected_seq_num_) {
    ESP_LOGW(TAG, "Sequence number mismatch: expected %d, got %d", this->expected_seq_num_, seq_num);
    this->receiving_packet_ = false;
    return;
  }

  // Append payload to receive buffer (full 8 bytes available)
  this->receive_buffer_.insert(this->receive_buffer_.end(), data.begin(), data.end());
  this->expected_seq_num_++;

  if (flags & FLAG_END) {
    // End of packet - process complete packet
    this->process_(this->receive_buffer_);
    this->receive_buffer_.clear();
    this->receiving_packet_ = false;
  }
}

uint32_t CanbusTransport::encode_fragment_id_(uint8_t seq_num, uint32_t flags, uint8_t session_id) const {
  uint32_t can_id = 0;

  // Base transport ID (bits 28-20)
  can_id |= (static_cast<uint32_t>(this->base_transport_id_) << BASE_ID_SHIFT) & BASE_ID_MASK;

  // Fragment sequence number (bits 19-12)
  can_id |= (static_cast<uint32_t>(seq_num) << FRAGMENT_SEQ_SHIFT) & FRAGMENT_SEQ_MASK;

  // Flags (bits 11-8)
  can_id |= (flags << FLAGS_SHIFT) & FLAGS_MASK;

  // Session ID (bits 7-0)
  can_id |= (static_cast<uint32_t>(session_id) << SESSION_ID_SHIFT) & SESSION_ID_MASK;

  return can_id;
}

bool CanbusTransport::decode_fragment_id_(uint32_t can_id, uint8_t &seq_num, uint32_t &flags,
                                          uint8_t &session_id) const {
  // Extract base transport ID and verify it matches
  uint32_t base_id = (can_id & BASE_ID_MASK) >> BASE_ID_SHIFT;
  if (base_id != this->base_transport_id_) {
    return false;
  }

  // Extract fragment information
  seq_num = static_cast<uint8_t>((can_id & FRAGMENT_SEQ_MASK) >> FRAGMENT_SEQ_SHIFT);
  flags = (can_id & FLAGS_MASK) >> FLAGS_SHIFT;
  session_id = static_cast<uint8_t>((can_id & SESSION_ID_MASK) >> SESSION_ID_SHIFT);

  return true;
}

bool CanbusTransport::is_transport_id_(uint32_t can_id) const {
  // Check if the base transport ID matches
  uint32_t base_id = (can_id & BASE_ID_MASK) >> BASE_ID_SHIFT;
  return base_id == this->base_transport_id_;
}

}  // namespace canbus
}  // namespace esphome
