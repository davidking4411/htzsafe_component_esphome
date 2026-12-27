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
    if (capturing_)
      capture_add_(byte);
    process_byte_(byte);
  }

  if (capturing_ && (now - capture_last_byte_ > CAPTURE_IDLE || now - capture_started_ > CAPTURE_MAX))
    capture_flush_();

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
      } else if (note_message_(current_id_)) {
        reset_parser_();  // scheduled check-in, not a trip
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

// Records a message from a known device. Returns true if it is a scheduled check-in.
//
// The sensors transmit on their own a fixed time after their last transmission, using the same
// header and ID as a real trip. A message that starts a new burst checkin_interval_ (+/- the
// tolerance) after the previous burst is treated as that check-in. The first message after boot
// has nothing to be compared with, so it always counts as a trip.
bool HTZSafe::note_message_(uint16_t identifier) {
  uint32_t now = millis();
  auto it = bursts_.find(identifier);
  bool first = it == bursts_.end();
  uint32_t gap = first ? 0 : now - it->second.started;  // wrap-safe

  if (!first && gap <= BURST_WINDOW)
    return it->second.checkin;

  bool checkin = false;
  if (!first && checkin_interval_ > 0) {
    uint32_t off = gap > checkin_interval_ ? gap - checkin_interval_ : checkin_interval_ - gap;
    checkin = off <= checkin_tolerance_;
  }
  bursts_[identifier] = Burst{now, checkin};
  if (checkin)
    ESP_LOGI(TAG, "Check-in from 0x%04x ignored (%u s after its last message)", identifier, (unsigned) (gap / 1000));

  if (capturing_)
    capture_flush_();
  capturing_ = true;
  capture_checkin_ = checkin;
  capture_first_ = first;
  capture_id_ = identifier;
  capture_gap_ = gap;
  capture_started_ = capture_last_byte_ = now;
  capture_total_ = capture_run_ = capture_best_run_ = 0;
  return checkin;
}

void HTZSafe::capture_add_(uint8_t byte) {
  if (capture_total_ < sizeof(capture_buf_))
    capture_buf_[capture_total_] = byte;
  capture_total_++;
  capture_run_ = byte == 0x92 ? capture_run_ + 1 : 0;
  if (capture_run_ > capture_best_run_)
    capture_best_run_ = capture_run_;
  capture_last_byte_ = millis();
}

// Example: "trip 34C1 gap=23696s bytes=31 run92=27 data=01 02 03 04 92 92"
void HTZSafe::capture_flush_() {
  capturing_ = false;
  char gap[16];
  if (capture_first_) {
    snprintf(gap, sizeof(gap), "boot");
  } else {
    snprintf(gap, sizeof(gap), "%us", (unsigned) (capture_gap_ / 1000));
  }
  char text[160];
  int len = snprintf(text, sizeof(text), "%s %04X gap=%s bytes=%u run92=%u data=", capture_checkin_ ? "check-in" : "trip",
                     capture_id_, gap, (unsigned) capture_total_, (unsigned) capture_best_run_);
  for (uint16_t i = 0; i < capture_total_ && i < sizeof(capture_buf_); i++)
    len += snprintf(text + len, sizeof(text) - len, i == 0 ? "%02X" : " %02X", capture_buf_[i]);

  ESP_LOGI(TAG, "Message: %s", text);
  if (last_message_sensor_ != nullptr)
    last_message_sensor_->publish_state(text);
}

void HTZSafe::activate_device_(uint16_t identifier) {
  auto it = sensors_.find(identifier);
  if (it == sensors_.end())
    return;
  // Every valid packet pushes the off-timer out; only publish on the rising edge
  if (active_devices_.find(identifier) == active_devices_.end()) {
    ESP_LOGI(TAG, "Activated device ID 0x%04x", identifier);
    it->second->publish_state(true);
  }
  active_devices_[identifier] = millis() + activation_duration_;
}

void HTZSafe::deactivate_device_(uint16_t identifier) {
  auto it = sensors_.find(identifier);
  if (it != sensors_.end()) {
    ESP_LOGI(TAG, "Deactivated device ID 0x%04x", identifier);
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
  char hex[sizeof(raw_buf_) * 3 + 1];
  for (uint8_t i = 0; i < raw_len_; i++)
    snprintf(hex + i * 3, 4, "%02X ", raw_buf_[i]);
  ESP_LOGI(TAG, "RAW (%u bytes): %s", raw_len_, hex);
  raw_len_ = 0;
}

void HTZSafe::dump_config() {
  ESP_LOGCONFIG(TAG, "HTZSafe:");
  ESP_LOGCONFIG(TAG, "  Log raw bytes: %s", YESNO(log_raw_));
  ESP_LOGCONFIG(TAG, "  Required 0x92 count: %u (0 = header+ID is enough)", required_0x92_count_);
  ESP_LOGCONFIG(TAG, "  Extra bytes before 0x92 run: %u", extra_bytes_);
  ESP_LOGCONFIG(TAG, "  Activation duration: %ums", (unsigned) activation_duration_);
  if (checkin_interval_ > 0) {
    ESP_LOGCONFIG(TAG, "  Check-in filter: %u s +/- %u s", (unsigned) (checkin_interval_ / 1000),
                  (unsigned) (checkin_tolerance_ / 1000));
  } else {
    ESP_LOGCONFIG(TAG, "  Check-in filter: off");
  }
  ESP_LOGCONFIG(TAG, "  Registered devices: %u", (unsigned) sensors_.size());
  for (const auto &entry : sensors_) {
    ESP_LOGCONFIG(TAG, "    - ID 0x%04x", entry.first);
  }
}

}  // namespace htzsafe
}  // namespace esphome
