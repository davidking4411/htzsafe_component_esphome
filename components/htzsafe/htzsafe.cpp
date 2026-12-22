#include "htzsafe.h"
#include "esphome/core/log.h"

namespace esphome {
namespace htzsafe {

static const char *TAG = "htzsafe";
static const uint8_t HEADER_BYTES[3] = {0xeb, 0xaf, 0x05};

void HTZSafe::setup() {
  for (const auto &entry : sensors_) {
    entry.second->publish_state(false);
  }
}

void HTZSafe::register_sensor(HTZSafeBinarySensor *sensor, uint16_t identifier) {
  sensors_[identifier] = sensor;
}

void HTZSafe::reset_parser_() {
  state_ = HEADER;
  header_idx_ = 0;
  id_idx_ = 0;
  extra_seen_ = 0;
  count_0x92_ = 0;
}

void HTZSafe::loop() {
  uint32_t now = millis();

  // Give up waiting for a 0x92 run (only relevant when required_0x92_count_ > 0)
  if ((state_ == EXTRA || state_ == PAYLOAD) && now - state_started_ > PENDING_WINDOW) {
    ESP_LOGD(TAG, "Timed out waiting for 0x92 run for 0x%04x (%d/%d seen)", current_id_, count_0x92_,
             required_0x92_count_);
    reset_parser_();
  }

  while (this->available()) {
    uint8_t byte;
    if (!this->read_byte(&byte))
      break;
    if (log_raw_)
      raw_add_(byte);
    process_byte_(byte);
  }

  // Flush a raw dump once the line has been quiet for a moment
  if (log_raw_ && raw_len_ > 0 && now - raw_last_byte_ms_ > RAW_IDLE_GAP)
    raw_flush_();

  // Deactivate expired devices (wrap-safe compare)
  std::vector<uint16_t> to_deactivate;
  for (auto &entry : active_devices_) {
    if ((int32_t) (now - entry.second) >= 0)
      to_deactivate.push_back(entry.first);
  }
  for (uint16_t id : to_deactivate)
    deactivate_device_(id);
}

// Byte-at-a-time state machine:
//   HEADER  -> match eb af 05 (resyncs on any stray 0xeb)
//   IDENT   -> read 2-byte device id; unknown ids are ignored
//   known id, required_0x92_count_ == 0 -> activate immediately
//   otherwise EXTRA (skip N bytes) -> PAYLOAD (count consecutive 0x92)
void HTZSafe::process_byte_(uint8_t byte) {
  switch (state_) {
    case HEADER:
      if (byte == HEADER_BYTES[header_idx_]) {
        header_idx_++;
        if (header_idx_ == 3) {
          state_ = IDENT;
          id_idx_ = 0;
          current_id_ = 0;
        }
      } else {
        // A mismatch might itself be the start of a new header
        header_idx_ = (byte == HEADER_BYTES[0]) ? 1 : 0;
      }
      break;

    case IDENT:
      current_id_ = (current_id_ << 8) | byte;
      if (++id_idx_ < 2)
        break;

      if (sensors_.find(current_id_) == sensors_.end()) {
        ESP_LOGW(TAG, "Unknown device identifier: 0x%04x", current_id_);
        reset_parser_();
      } else if (required_0x92_count_ == 0) {
        activate_device_(current_id_);
        reset_parser_();
      } else {
        state_ = EXTRA;
        extra_seen_ = 0;
        count_0x92_ = 0;
        state_started_ = millis();
        if (extra_bytes_ == 0)
          state_ = PAYLOAD;
      }
      break;

    case EXTRA:
      if (++extra_seen_ >= extra_bytes_)
        state_ = PAYLOAD;
      break;

    case PAYLOAD:
      if (byte == 0x92) {
        if (++count_0x92_ >= required_0x92_count_) {
          activate_device_(current_id_);
          reset_parser_();
        }
      } else {
        ESP_LOGD(TAG, "Non-0x92 byte 0x%02x after %d x 0x92 for 0x%04x, resetting", byte, count_0x92_, current_id_);
        reset_parser_();
        process_byte_(byte);  // this byte may be the start of the next header
      }
      break;
  }
}

void HTZSafe::activate_device_(uint16_t identifier) {
  auto it = sensors_.find(identifier);
  if (it == sensors_.end())
    return;
  // Every valid packet pushes the off-timer out; only publish on the rising edge
  if (active_devices_.find(identifier) == active_devices_.end()) {
    ESP_LOGI(TAG, "Activated device: %s (ID: 0x%04x)", it->second->get_name().c_str(), identifier);
    it->second->publish_state(true);
  }
  active_devices_[identifier] = millis() + activation_duration_;
}

void HTZSafe::deactivate_device_(uint16_t identifier) {
  auto it = sensors_.find(identifier);
  if (it != sensors_.end()) {
    ESP_LOGI(TAG, "Deactivated device: %s (ID: 0x%04x)", it->second->get_name().c_str(), identifier);
    it->second->publish_state(false);
  }
  active_devices_.erase(identifier);
}

void HTZSafe::raw_add_(uint8_t byte) {
  if (raw_len_ >= sizeof(raw_buf_))
    raw_flush_();
  raw_buf_[raw_len_++] = byte;
  raw_last_byte_ms_ = millis();
}

void HTZSafe::raw_flush_() {
  if (raw_len_ == 0)
    return;
  ESP_LOGI(TAG, "RAW (%u bytes): %s", raw_len_, format_hex_pretty(raw_buf_, raw_len_).c_str());
  raw_len_ = 0;
}

void HTZSafe::dump_config() {
  ESP_LOGCONFIG(TAG, "HTZSafe:");
  ESP_LOGCONFIG(TAG, "  Log raw bytes: %s", YESNO(log_raw_));
  ESP_LOGCONFIG(TAG, "  Required 0x92 count: %u (0 = header+ID is enough)", required_0x92_count_);
  ESP_LOGCONFIG(TAG, "  Extra bytes before 0x92 run: %u", extra_bytes_);
  ESP_LOGCONFIG(TAG, "  Activation duration: %ums", (unsigned) activation_duration_);
  ESP_LOGCONFIG(TAG, "  Registered devices: %u", (unsigned) sensors_.size());
  for (const auto &entry : sensors_) {
    ESP_LOGCONFIG(TAG, "    - %s (ID: 0x%04x)", entry.second->get_name().c_str(), entry.first);
  }
}

}  // namespace htzsafe
}  // namespace esphome
