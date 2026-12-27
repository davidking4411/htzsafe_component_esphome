#pragma once

#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include <map>
#include <vector>

namespace esphome {
namespace htzsafe {

class HTZSafe;

class HTZSafeBinarySensor : public binary_sensor::BinarySensor, public Component {
 public:
  void set_parent(HTZSafe *parent) { parent_ = parent; }
  void set_device_id(uint16_t device_id) { device_id_ = device_id; }
  uint16_t get_device_id() const { return device_id_; }

 protected:
  HTZSafe *parent_;
  uint16_t device_id_;
};

class HTZSafe : public Component, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;

  void register_sensor(HTZSafeBinarySensor *sensor, uint16_t identifier);

  // Tunables (set from YAML via __init__.py)
  void set_log_raw(bool v) { log_raw_ = v; }
  void set_required_0x92_count(uint8_t v) { required_0x92_count_ = v; }
  void set_extra_bytes(uint8_t v) { extra_bytes_ = v; }
  void set_activation_duration(uint32_t ms) { activation_duration_ = ms; }
  void set_checkin_interval(uint32_t ms) { checkin_interval_ = ms; }
  void set_checkin_tolerance(uint32_t ms) { checkin_tolerance_ = ms; }
  void set_last_message_sensor(text_sensor::TextSensor *sensor) { last_message_sensor_ = sensor; }

 protected:
  enum State : uint8_t { HEADER, IDENT, EXTRA, PAYLOAD };

  // When a device was last heard from, and whether that burst was judged a check-in
  struct Burst {
    uint32_t started;
    bool checkin;
  };

  void process_byte_(uint8_t byte);
  bool note_message_(uint16_t identifier);
  void capture_add_(uint8_t byte);
  void capture_flush_();
  void reset_parser_();
  void activate_device_(uint16_t identifier);
  void deactivate_device_(uint16_t identifier);
  void raw_add_(uint8_t byte);
  void raw_flush_();

  std::map<uint16_t, HTZSafeBinarySensor *> sensors_;
  std::map<uint16_t, uint32_t> active_devices_;  // identifier -> deactivation time

  std::map<uint16_t, Burst> bursts_;             // identifier -> latest burst

  // Capture of the bytes that follow a known ID, for the last_message sensor
  bool capturing_ = false;
  bool capture_checkin_ = false;
  bool capture_first_ = false;    // first message since boot, so there is no gap to report
  uint16_t capture_id_ = 0;
  uint32_t capture_gap_ = 0;
  uint32_t capture_started_ = 0;
  uint32_t capture_last_byte_ = 0;
  uint16_t capture_total_ = 0;
  uint16_t capture_run_ = 0;      // current run of 0x92
  uint16_t capture_best_run_ = 0; // longest run of 0x92
  uint8_t capture_buf_[24];

  // Parser state machine
  State state_ = HEADER;
  uint8_t header_idx_ = 0;
  uint8_t id_idx_ = 0;
  uint16_t current_id_ = 0;
  uint8_t extra_seen_ = 0;
  uint8_t count_0x92_ = 0;
  uint32_t state_started_ = 0;

  // Raw dump buffer
  uint8_t raw_buf_[64];
  uint8_t raw_len_ = 0;
  uint32_t raw_last_byte_ms_ = 0;

  // Config
  bool log_raw_ = false;
  uint8_t required_0x92_count_ = 0;  // 0 = activate as soon as header + known ID is seen
  uint8_t extra_bytes_ = 4;          // bytes between ID and the 0x92 run (only used if count > 0)
  uint32_t activation_duration_ = 5000;

  uint32_t checkin_interval_ = 0;  // 0 = check-in filter off
  uint32_t checkin_tolerance_ = 300000;
  text_sensor::TextSensor *last_message_sensor_{nullptr};

  static const uint32_t BURST_WINDOW = 5000;   // ms; repeats inside this belong to the same burst
  static const uint32_t CAPTURE_IDLE = 500;    // ms of silence that ends a capture
  static const uint32_t CAPTURE_MAX = 4000;    // ms; longest capture
  static const uint32_t PENDING_WINDOW = 2000;  // ms to wait for the 0x92 run
  static const uint32_t RAW_IDLE_GAP = 30;      // ms of silence that ends a raw "packet"
};

}  // namespace htzsafe
}  // namespace esphome
