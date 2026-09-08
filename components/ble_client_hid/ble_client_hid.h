#include <map>
#include <vector>
#include "esphome/core/component.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

#ifdef USE_API
#include "esphome/components/api/custom_api_device.h"
#endif

#include "hid_parser.h"

#ifdef USE_ESP32

namespace esphome {
namespace ble_client_hid {

namespace espbt = esphome::esp32_ble_tracker;

enum class HIDState {
  // Initial state
  INIT,
  SETUP,

  HID_SERVICE_FOUND,

  NO_HID_SERVICE,

  // Client is connected, service discovery done, cold path: read chars
  BLE_CONNECTED,

  // Start reading relevant client characteristics
  READING_CHARS,

  // Finished reading client characteristics
  READ_CHARS,

  // Configure BLE client with read chars
  CONFIGURING,

  // Report map is ready, waiting for notify registrations to complete
  NOTIFICATIONS_REGISTERING,

  NOTIFICATIONS_REGISTERED,

  HID_CONFIGURED,
};

class GATTReadData {
 public:
  GATTReadData(uint16_t handle, uint8_t *value, uint16_t value_len) {
    this->handle_ = handle;
    this->value_len_ = value_len;
    this->value_ = new uint8_t[value_len];
    memcpy(this->value_, value, sizeof(uint8_t) * value_len);
  }

  ~GATTReadData() {
    delete[] value_;
  }

 public:
  uint8_t *value_;
  uint16_t value_len_;
  uint16_t handle_;
};

#ifdef USE_API
class BLEClientHID : public Component,
                     public api::CustomAPIDevice,
                     public ble_client::BLEClientNode {
#else
class BLEClientHID : public Component,
                     public ble_client::BLEClientNode {
#endif

 public:
  void loop() override;

  void gattc_event_handler(
      esp_gattc_cb_event_t event,
      esp_gatt_if_t gattc_if,
      esp_ble_gattc_cb_param_t *param) override;

  void dump_config() override;

  void schedule_read_char(
      ble_client::BLECharacteristic *characteristic);

  void on_gatt_read_finished(GATTReadData *data);

  void gap_event_handler(
      esp_gap_ble_cb_event_t event,
      esp_ble_gap_cb_param_t *param) override;

  void read_client_characteristics();

  float get_setup_priority() const override {
    return setup_priority::AFTER_BLUETOOTH;
  }

  void register_last_event_usage_text_sensor(
      text_sensor::TextSensor *last_event_usage_text_sensor);

  void register_last_event_code_text_sensor(
      text_sensor::TextSensor *last_event_code_text_sensor);

  void register_last_event_value_sensor(
      sensor::Sensor *last_event_value_sensor);

  void register_battery_sensor(
      sensor::Sensor *battery_sensor);

  void configure_hid_client();

  // 0 disables the keepalive. Otherwise a small GATT read is issued on the
  // idle link every interval to keep the peripheral from going to sleep.
  void set_keepalive_interval(uint32_t interval_ms) {
    this->keepalive_interval_ms_ = interval_ms;
  }

  // Runtime gate for the keepalive, so it can follow whatever the device is
  // actually doing (e.g. only hold the link while the amplifier is on).
  // Has no effect unless keepalive_interval is configured.
  void set_keepalive_enabled(bool enabled);

  bool is_keepalive_enabled() const { return this->keepalive_enabled_; }

  // Slave latency: how many connection events the remote may skip while it
  // has nothing to send. It does NOT delay key presses (the peripheral may
  // always transmit at the next event), it only cuts its idle radio wake-ups.
  void set_conn_latency(uint16_t latency) {
    this->conn_latency_ = latency;
    this->has_conn_latency_override_ = true;
  }

 protected:
  // A buffered input report that arrived before the report map was ready.
  struct EarlyReport {
    uint16_t handle;
    std::vector<uint8_t> value;
  };

  // Collect the notify-capable handles (HID reports + battery) from the
  // freshly discovered services. Returns false if the HID service is missing.
  bool collect_notify_handles_(std::vector<uint16_t> &hid_handles,
                               uint16_t &battery_handle);

  // Register for notifications on the given handles. The parent BLEClient
  // writes the CCCD descriptor when ESP_GATTC_REG_FOR_NOTIFY_EVT arrives.
  void start_notify_registration_(const std::vector<uint16_t> &handles);

  // Called once the notify registrations and the report map are both ready.
  void on_notifications_ready_();

  // Decide whether a connection parameter update is needed at all.
  void maybe_update_conn_params_();

  void finish_configuration_();

  void maybe_send_keepalive_();

  // Fills `out` with the connection parameters we want to run at.
  bool build_desired_conn_params_(esp_ble_conn_update_params_t &out);

  void process_input_report_(uint16_t handle, const uint8_t *value,
                             uint16_t value_len);

  void reset_connection_state_();

  uint8_t *parse_characteristic_data(
      ble_client::BLEService *service,
      uint16_t uuid);

  // ---- Cached across disconnects (handles are stable for the same peer) ----
  HIDReportMap *hid_report_map = nullptr;
  std::map<uint16_t, uint8_t> handle_report_id;
  std::vector<uint16_t> cached_notify_handles_;
  uint16_t battery_handle = 0;
  uint16_t keepalive_read_handle_ = 0;
  bool cache_valid_ = false;
  bool has_preferred_conn_params_ = false;
  esp_ble_conn_update_params_t preferred_conn_params = {0};

  // ---- Per-connection state ----
  std::map<uint16_t, GATTReadData *> handles_to_read;
  std::vector<EarlyReport> early_reports_;
  std::vector<uint16_t> handles_pending_notify_reg_;
  bool notify_registered_ = false;
  bool warm_start_ = false;
  uint32_t keepalive_interval_ms_ = 0;
  uint32_t last_activity_ms_ = 0;
  uint16_t conn_latency_ = 0;
  bool has_conn_latency_override_ = false;
  bool keepalive_enabled_ = true;

  text_sensor::TextSensor *last_event_usage_text_sensor = nullptr;
  text_sensor::TextSensor *last_event_code_text_sensor = nullptr;
  sensor::Sensor *last_event_value_sensor = nullptr;
  sensor::Sensor *battery_sensor = nullptr;

  HIDState hid_state = HIDState::INIT;

  uint16_t vendor_id = 0;
  uint16_t product_id = 0;
  uint16_t version = 0;

  std::string device_name;
  std::string manufacturer;
  std::string serial_number;
};

}  // namespace ble_client_hid
}  // namespace esphome

#endif
