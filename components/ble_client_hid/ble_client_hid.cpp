#include "ble_client_hid.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>

#include "usages.h"

#ifdef USE_ESP32

namespace esphome {
namespace ble_client_hid {

static const char *const TAG = "ble_client_hid";

// Input reports that arrive before the report map is parsed (cold start only)
// are buffered up to this many entries and replayed afterwards.
static const size_t MAX_EARLY_REPORTS = 8;

void BLEClientHID::loop() {
  switch (this->hid_state) {
    case HIDState::BLE_CONNECTED:
      // Cold path: the report map is not cached yet, read everything.
      this->read_client_characteristics();  // finished when
                                            // hid_state = HIDState::READ_CHARS
      if (this->hid_state == HIDState::BLE_CONNECTED) {
        this->hid_state = HIDState::READING_CHARS;
      }
      break;

    case HIDState::READ_CHARS:
      this->hid_state = HIDState::CONFIGURING;
      this->configure_hid_client();
      break;

    case HIDState::HID_CONFIGURED:
      this->maybe_send_keepalive_();
      break;

    default:
      break;
  }
}

void BLEClientHID::set_keepalive_enabled(bool enabled) {
  if (enabled == this->keepalive_enabled_) {
    return;
  }
  this->keepalive_enabled_ = enabled;
  if (this->keepalive_interval_ms_ == 0) {
    return;  // nothing configured, nothing to say
  }
  if (enabled) {
    // Start the window now: whatever just enabled this was activity too.
    this->last_activity_ms_ = millis();
    ESP_LOGD(TAG, "Keepalive enabled, holding the link every %" PRIu32 " ms",
             this->keepalive_interval_ms_);
  } else {
    ESP_LOGD(TAG, "Keepalive disabled, letting the peripheral sleep");
    if (this->hid_state != HIDState::HID_CONFIGURED) {
      // Already disconnected, and from here on that is the intended state.
      this->status_clear_warning();
    }
  }
}

void BLEClientHID::maybe_send_keepalive_() {
  if (!this->keepalive_enabled_ || this->keepalive_interval_ms_ == 0 ||
      this->keepalive_read_handle_ == 0) {
    return;
  }
  uint32_t now = millis();
  if (now - this->last_activity_ms_ < this->keepalive_interval_ms_) {
    return;
  }
  this->last_activity_ms_ = now;
  ESP_LOGD(TAG, "Keepalive: reading handle %d", this->keepalive_read_handle_);
  auto status = esp_ble_gattc_read_char(
      this->parent()->get_gattc_if(), this->parent()->get_conn_id(),
      this->keepalive_read_handle_, ESP_GATT_AUTH_REQ_NO_MITM);
  if (status != ESP_OK) {
    ESP_LOGW(TAG, "Keepalive read failed with status=%d", status);
  }
}

void BLEClientHID::dump_config() {
  ESP_LOGCONFIG(TAG, "BLE Client HID:");
  ESP_LOGCONFIG(TAG, "  MAC address        : %s",
                this->parent()->address_str());
  ESP_LOGCONFIG(TAG, "  Report map cached  : %s", YESNO(this->cache_valid_));
  ESP_LOGCONFIG(TAG, "  Keepalive interval : %" PRIu32 " ms", this->keepalive_interval_ms_);
  ESP_LOGCONFIG(TAG, "  Keepalive enabled  : %s", YESNO(this->keepalive_enabled_));
}

void BLEClientHID::gap_event_handler(esp_gap_ble_cb_event_t event,
                                     esp_ble_gap_cb_param_t *param) {
  switch (event) {
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
      if (memcmp(param->update_conn_params.bda, this->parent()->get_remote_bda(), 6) != 0)
        break;
      // Informational only. esp32_ble currently consumes this event and does
      // not forward it here, so nothing may depend on it arriving.
      ESP_LOGI(TAG, "Updated conn params to interval=%.2f ms, latency=%u, timeout=%.1f ms",
               param->update_conn_params.conn_int * 1.25f, param->update_conn_params.latency,
               param->update_conn_params.timeout * 10.f);
      break;
    default:
      break;
  }
}

// ---------------------------------------------------------------------------
// Connection setup
// ---------------------------------------------------------------------------

void BLEClientHID::reset_connection_state_() {
  this->hid_state = HIDState::INIT;
  for (auto &kv : this->handles_to_read) {
    delete kv.second;
  }
  this->handles_to_read.clear();
  this->early_reports_.clear();
  this->handles_pending_notify_reg_.clear();
  this->notify_registered_ = false;
  this->warm_start_ = false;
}

bool BLEClientHID::collect_notify_handles_(std::vector<uint16_t> &hid_handles,
                                           uint16_t &battery_handle) {
  using namespace ble_client;
  hid_handles.clear();
  battery_handle = 0;

  BLEService *hid_service = this->parent()->get_service(ESP_GATT_UUID_HID_SVC);
  if (hid_service == nullptr) {
    return false;
  }
  // get_characteristic() forces the lazy characteristic parsing of the service
  hid_service->get_characteristic(ESP_GATT_UUID_HID_REPORT_MAP);
  for (auto *chr : hid_service->characteristics) {
    if (chr->uuid.get_uuid().uuid.uuid16 != ESP_GATT_UUID_HID_REPORT) {
      continue;
    }
    if ((chr->properties & ESP_GATT_CHAR_PROP_BIT_NOTIFY) == 0) {
      continue;
    }
    hid_handles.push_back(chr->handle);
  }

  BLEService *battery_service =
      this->parent()->get_service(ESP_GATT_UUID_BATTERY_SERVICE_SVC);
  if (battery_service != nullptr) {
    BLECharacteristic *battery_level_char =
        battery_service->get_characteristic(ESP_GATT_UUID_BATTERY_LEVEL);
    if (battery_level_char != nullptr &&
        (battery_level_char->properties & ESP_GATT_CHAR_PROP_BIT_NOTIFY) != 0) {
      battery_handle = battery_level_char->handle;
    }
    if (battery_level_char != nullptr &&
        (battery_level_char->properties & ESP_GATT_CHAR_PROP_BIT_READ) != 0) {
      this->keepalive_read_handle_ = battery_level_char->handle;
    }
  }
  if (this->keepalive_read_handle_ == 0) {
    // fall back to the (small, always readable) GAP device name
    BLEService *gap = this->parent()->get_service(0x1800);
    BLECharacteristic *name_char =
        gap != nullptr ? gap->get_characteristic(ESP_GATT_UUID_GAP_DEVICE_NAME) : nullptr;
    if (name_char != nullptr && (name_char->properties & ESP_GATT_CHAR_PROP_BIT_READ) != 0) {
      this->keepalive_read_handle_ = name_char->handle;
    }
  }
  return true;
}

void BLEClientHID::start_notify_registration_(const std::vector<uint16_t> &handles) {
  this->handles_pending_notify_reg_.clear();
  this->notify_registered_ = false;
  for (uint16_t handle : handles) {
    auto status = esp_ble_gattc_register_for_notify(
        this->parent()->get_gattc_if(), this->parent()->get_remote_bda(), handle);
    if (status != ESP_OK) {
      ESP_LOGW(TAG, "Register for notify failed for handle %d with status=%d",
               handle, status);
      continue;
    }
    this->handles_pending_notify_reg_.push_back(handle);
  }
  ESP_LOGD(TAG, "Registering for notify on %u handles",
           (unsigned) this->handles_pending_notify_reg_.size());
  if (this->handles_pending_notify_reg_.empty()) {
    this->notify_registered_ = true;
  }
}

void BLEClientHID::on_notifications_ready_() {
  this->hid_state = HIDState::NOTIFICATIONS_REGISTERED;
  this->maybe_update_conn_params_();
}

bool BLEClientHID::build_desired_conn_params_(esp_ble_conn_update_params_t &out) {
  memset(&out, 0, sizeof(out));
  if (this->has_preferred_conn_params_) {
    out = this->preferred_conn_params;
  } else {
    esp_gap_conn_params_t current;
    if (esp_ble_get_current_conn_params(this->parent()->get_remote_bda(), &current) != ESP_OK) {
      return false;
    }
    out.min_int = current.interval;
    out.max_int = current.interval;
    out.latency = current.latency;
    out.timeout = current.timeout;
  }
  if (out.max_int == 0) {
    return false;
  }
  if (this->has_conn_latency_override_) {
    out.latency = this->conn_latency_;
    // The link must survive a full latency window: the spec requires
    // timeout > (1 + latency) * max_interval * 2. Units: interval is 1.25 ms,
    // timeout is 10 ms, so the bound in timeout units is
    // (1 + latency) * max_int / 4. Keep 50% headroom on top of that.
    uint32_t required = ((1u + out.latency) * out.max_int * 3u + 7u) / 8u;
    if (required < 10u) {
      required = 10u;  // controller minimum (100 ms)
    }
    if (required > 3200u) {
      ESP_LOGW(TAG, "conn_latency %u is too large for a %.2f ms interval, ignoring",
               out.latency, out.max_int * 1.25f);
      out.latency = 0;
    } else if (out.timeout < required) {
      ESP_LOGD(TAG, "Raising supervision timeout to %.1f ms to allow latency %u",
               required * 10.f, out.latency);
      out.timeout = required;
    }
  }
  memcpy(out.bda, this->parent()->get_remote_bda(), 6);
  return true;
}

void BLEClientHID::maybe_update_conn_params_() {
  esp_ble_conn_update_params_t desired;
  if (!this->build_desired_conn_params_(desired)) {
    this->finish_configuration_();
    return;
  }
  esp_gap_conn_params_t current;
  if (esp_ble_get_current_conn_params(this->parent()->get_remote_bda(), &current) == ESP_OK) {
    bool interval_ok = current.interval >= desired.min_int && current.interval <= desired.max_int;
    if (interval_ok && current.latency == desired.latency && current.timeout == desired.timeout) {
      ESP_LOGD(TAG, "Conn params already as desired, no update");
      this->finish_configuration_();
      return;
    }
  }
  ESP_LOGI(TAG, "Requesting conn params: interval %.2f - %.2f ms, latency %u, timeout %.1f ms",
           desired.min_int * 1.25f, desired.max_int * 1.25f, desired.latency,
           desired.timeout * 10.f);
  this->preferred_conn_params = desired;
  auto status = esp_ble_gap_update_conn_params(&this->preferred_conn_params);
  if (status != ESP_OK) {
    ESP_LOGW(TAG, "Conn param update request failed with status=%d", status);
  }
  // Deliberately not waiting for ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT: esp32_ble
  // consumes that event and never forwards it to BLE client nodes, so waiting
  // would stall here forever. The link is fully usable on the old parameters
  // either way, and esp32_ble logs a warning if the peer rejects the update.
  this->finish_configuration_();
}

void BLEClientHID::finish_configuration_() {
  this->hid_state = HIDState::HID_CONFIGURED;
  this->last_activity_ms_ = millis();
  this->node_state = espbt::ClientState::ESTABLISHED;
  this->status_clear_warning();
  ESP_LOGI(TAG, "[%s] HID client ready (%s start)", this->parent()->address_str(),
           this->warm_start_ ? "warm" : "cold");
}

// ---------------------------------------------------------------------------
// Cold path: read characteristics and parse the report map
// ---------------------------------------------------------------------------

void BLEClientHID::read_client_characteristics() {
  ESP_LOGD(TAG, "Reading client characteristics");
  using namespace ble_client;
  BLEService *device_info_service =
      this->parent()->get_service(ESP_GATT_UUID_DEVICE_INFO_SVC);

  BLEService *hid_service = this->parent()->get_service(ESP_GATT_UUID_HID_SVC);
  BLEService *generic_access_service = this->parent()->get_service(0x1800);

  if (generic_access_service != nullptr) {
    BLECharacteristic *device_name_char =
        generic_access_service->get_characteristic(
            ESP_GATT_UUID_GAP_DEVICE_NAME);
    BLECharacteristic *pref_conn_params_char = generic_access_service->get_characteristic(ESP_GATT_UUID_GAP_PREF_CONN_PARAM);
    this->schedule_read_char(pref_conn_params_char);
    this->schedule_read_char(device_name_char);
  }
  if (device_info_service != nullptr) {
    BLECharacteristic *pnp_id_char =
        device_info_service->get_characteristic(ESP_GATT_UUID_PNP_ID);
    this->schedule_read_char(pnp_id_char);
    BLECharacteristic *manufacturer_char =
        device_info_service->get_characteristic(ESP_GATT_UUID_MANU_NAME);
    this->schedule_read_char(manufacturer_char);
    BLECharacteristic *serial_number_char =
        device_info_service->get_characteristic(
            ESP_GATT_UUID_SERIAL_NUMBER_STR);
    this->schedule_read_char(serial_number_char);
  }
  if (hid_service != nullptr) {
    BLECharacteristic *hid_report_map_char =
        hid_service->get_characteristic(ESP_GATT_UUID_HID_REPORT_MAP);
    this->schedule_read_char(hid_report_map_char);
    ESP_LOGD(TAG, "Found %u characteristics",
             (unsigned) hid_service->characteristics.size());
    for (auto *chr : hid_service->characteristics) {
      if (chr->uuid.get_uuid().uuid.uuid16 != ESP_GATT_UUID_HID_REPORT) {
        continue;
      }

      BLEDescriptor *rpt_ref_desc =
          chr->get_descriptor(ESP_GATT_UUID_RPT_REF_DESCR);
      if (rpt_ref_desc != nullptr) {
        if (esp_ble_gattc_read_char_descr(
                this->parent()->get_gattc_if(), this->parent()->get_conn_id(),
                rpt_ref_desc->handle, ESP_GATT_AUTH_REQ_NO_MITM) != ESP_OK) {
          ESP_LOGW(TAG, "scheduling reading of RPT_REF_DESCR failed.");
        }
        this->handles_to_read.insert(
            std::make_pair(rpt_ref_desc->handle, nullptr));
      }
    }
  }
  if (this->handles_to_read.empty()) {
    // nothing to wait for
    this->hid_state = HIDState::READ_CHARS;
  }
}

void BLEClientHID::on_gatt_read_finished(GATTReadData *data) {
  std::map<uint16_t, GATTReadData *>::iterator itr;
  itr = this->handles_to_read.find(data->handle_);
  if (itr != this->handles_to_read.end()) {
    delete itr->second;  // no-op for nullptr, avoids a leak on duplicate reads
    itr->second = data;
  } else {
    delete data;
    return;
  }
  // check if all handles have been read:
  for (auto const &element : this->handles_to_read) {
    if (element.second == nullptr) {
      return;
    }
  }
  if (this->hid_state == HIDState::READING_CHARS) {
    this->hid_state = HIDState::READ_CHARS;
  }
}

// ---------------------------------------------------------------------------
// GATTC events
// ---------------------------------------------------------------------------

void BLEClientHID::gattc_event_handler(esp_gattc_cb_event_t event,
                                       esp_gatt_if_t gattc_if,
                                       esp_ble_gattc_cb_param_t *param) {
  esp_ble_gattc_cb_param_t *p_data = param;
  switch (event) {
    case ESP_GATTC_CONNECT_EVT: {
      this->reset_connection_state_();
      // Keep the parent from releasing the discovered services until we are
      // really done with them (it does so once every node is ESTABLISHED).
      this->node_state = espbt::ClientState::CONNECTED;
      auto ret = esp_ble_set_encryption(param->connect.remote_bda,
                                        ESP_BLE_SEC_ENCRYPT);
      if (ret) {
        ESP_LOGE(TAG, "[%d] [%s] esp_ble_set_encryption error, status=%d",
                 this->parent()->get_connection_index(),
                 this->parent()->address_str(), ret);
      }
      esp_gap_conn_params_t params;
      ret = esp_ble_get_current_conn_params(
          this->parent()->get_remote_bda(), &params);
      if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to get conn params");
      } else {
        ESP_LOGI(TAG, "conn params: interval=%u, latency=%u, timeout=%u",
                 params.interval, params.latency, params.timeout);
      }
      break;
    }
    case ESP_GATTC_DISCONNECT_EVT: {
      // A peripheral that is allowed to sleep is expected to drop the link, so
      // that is normal operation rather than a fault. Only flag a disconnect
      // while the keepalive is holding the link, where it is unexpected.
      bool expected = this->keepalive_interval_ms_ != 0 && !this->keepalive_enabled_;
      if (expected) {
        ESP_LOGD(TAG, "[%s] Disconnected (keepalive off, peripheral may sleep)",
                 this->parent()->address_str());
      } else {
        ESP_LOGW(TAG, "[%s] Disconnected!", this->parent()->address_str());
        this->status_set_warning("Disconnected");
      }
      this->reset_connection_state_();
      break;
    }
    case ESP_GATTC_SEARCH_RES_EVT: {
      if (p_data->search_res.srvc_id.uuid.uuid.uuid16 ==
          ESP_GATT_UUID_HID_SVC) {
        this->hid_state = HIDState::HID_SERVICE_FOUND;
        ESP_LOGD(TAG, "GATT HID service found on device %s",
                 this->parent()->address_str());
      }
      break;
    }
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      if (this->hid_state != HIDState::HID_SERVICE_FOUND) {
        // service not found
        ESP_LOGW(TAG, "No GATT HID service found on device %s",
                 this->parent()->address_str());
        this->hid_state = HIDState::NO_HID_SERVICE;
        this->status_set_warning("Invalid device config");
        break;
      }
      ESP_LOGD(TAG, "GATTC search finished with status code %d",
               p_data->search_cmpl.status);
      this->node_state = espbt::ClientState::CONNECTED;

      // Subscribe to the input reports as early as possible: the remote
      // delivers the (still pressed) wake-up key as soon as notifications
      // are enabled, and every millisecond before that is a lost key press.
      std::vector<uint16_t> hid_handles;
      uint16_t bat_handle = 0;
      if (!this->collect_notify_handles_(hid_handles, bat_handle)) {
        ESP_LOGW(TAG, "HID service vanished after discovery");
        this->hid_state = HIDState::NO_HID_SERVICE;
        break;
      }

      this->warm_start_ = this->cache_valid_ && this->hid_report_map != nullptr &&
                          hid_handles == this->cached_notify_handles_ &&
                          bat_handle == this->battery_handle;
      if (this->cache_valid_ && !this->warm_start_) {
        ESP_LOGW(TAG, "Peripheral handles changed since last connection, rebuilding cache");
        this->cache_valid_ = false;
      }
      this->battery_handle = bat_handle;

      std::vector<uint16_t> all_handles = hid_handles;
      if (bat_handle != 0) {
        all_handles.push_back(bat_handle);
      }
      this->start_notify_registration_(all_handles);

      if (this->warm_start_) {
        ESP_LOGI(TAG, "Warm start: report map cached, skipping characteristic reads");
        this->hid_state = HIDState::NOTIFICATIONS_REGISTERING;
        if (this->notify_registered_) {
          this->on_notifications_ready_();
        }
      } else {
        // loop() will read the characteristics and parse the report map;
        // early notifications are buffered meanwhile.
        this->hid_state = HIDState::BLE_CONNECTED;
      }
      break;
    }
    case ESP_GATTC_READ_CHAR_EVT:
    case ESP_GATTC_READ_DESCR_EVT: {
      if (param->read.conn_id != this->parent()->get_conn_id()) break;
      if (param->read.status != ESP_OK) {
        ESP_LOGW(TAG, "GATTC read failed with status code %d",
                 param->read.status);
        break;
      }
      GATTReadData *data = new GATTReadData(
          param->read.handle, param->read.value, param->read.value_len);
      this->on_gatt_read_finished(data);
      break;
    }
    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.conn_id != this->parent()->get_conn_id()) break;
      this->last_activity_ms_ = millis();
      uint16_t handle = p_data->notify.handle;
      if (this->battery_handle != 0 && handle == this->battery_handle) {
        if (this->battery_sensor != nullptr && p_data->notify.value_len >= 1) {
          this->battery_sensor->publish_state(p_data->notify.value[0]);
        }
        break;
      }
      if (this->hid_report_map == nullptr) {
        // Cold start: report map not parsed yet, keep the report for later.
        if (this->early_reports_.size() < MAX_EARLY_REPORTS) {
          EarlyReport report;
          report.handle = handle;
          report.value.assign(p_data->notify.value,
                              p_data->notify.value + p_data->notify.value_len);
          this->early_reports_.push_back(std::move(report));
          ESP_LOGD(TAG, "Buffered early HID report from handle %d", handle);
        } else {
          ESP_LOGW(TAG, "Dropping early HID report from handle %d (buffer full)", handle);
        }
        break;
      }
      this->process_input_report_(handle, p_data->notify.value,
                                  p_data->notify.value_len);
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
      uint16_t handle = param->reg_for_notify.handle;
      auto it = std::find(this->handles_pending_notify_reg_.begin(),
                          this->handles_pending_notify_reg_.end(), handle);
      if (it == this->handles_pending_notify_reg_.end()) {
        break;  // not one of ours
      }
      if (param->reg_for_notify.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Notify registration for handle %d failed with status=%d",
                 handle, param->reg_for_notify.status);
      }
      this->handles_pending_notify_reg_.erase(it);
      if (this->handles_pending_notify_reg_.empty()) {
        this->notify_registered_ = true;
        ESP_LOGD(TAG, "All notify registrations done");
        if (this->hid_state == HIDState::NOTIFICATIONS_REGISTERING) {
          this->on_notifications_ready_();
        }
      }
      break;
    }
    default: {
      break;
    }
  }
}

// ---------------------------------------------------------------------------
// Input reports
// ---------------------------------------------------------------------------

void BLEClientHID::process_input_report_(uint16_t handle, const uint8_t *value,
                                         uint16_t value_len) {
  ESP_LOGD(TAG, "Received HID input report from handle %d", handle);
  auto rid = this->handle_report_id.find(handle);
  if (rid == this->handle_report_id.end()) {
    ESP_LOGW(TAG, "No report id known for handle %d, ignoring report", handle);
    return;
  }
  uint8_t *data = new uint8_t[value_len + 1];
  memcpy(data + 1, value, value_len);
  data[0] = rid->second;
  std::vector<HIDReportItemValue> hid_report_values =
      this->hid_report_map->parse(data);
  if (hid_report_values.size() == 0) {
    delete[] data;
    return;
  }
  for (HIDReportItemValue value : hid_report_values) {
    std::string usage;
    const auto &usage_pages = get_usage_pages();
    if (usage_pages.count(value.usage.page) > 0 &&
        usage_pages.at(value.usage.page).usages_.count(value.usage.usage) > 0) {
      usage = usage_pages.at(value.usage.page).usages_.at(value.usage.usage);
    } else {
      usage = std::to_string(value.usage.page) + "_" +
              std::to_string(value.usage.usage);
    }
    #ifdef USE_API
    this->fire_homeassistant_event("esphome.hid_events", {{"usage", usage}, {"value", std::to_string(value.value)}});
    #endif
    // Publish the value and the code first: publish_state() runs the user's
    // on_value automations synchronously, and those read the value sensor to
    // tell a press from a release. Publishing the usage last means the value
    // is already in place, so no automation has to race it with a delay.
    if (this->last_event_value_sensor != nullptr) {
      this->last_event_value_sensor->publish_state(value.value);
    }
    if(this->last_event_code_text_sensor != nullptr){
      std::string event_code = std::to_string(value.usage.page) + "_" +
                               std::to_string(value.usage.usage);
      this->last_event_code_text_sensor->publish_state(event_code);
    }
    if(this->last_event_usage_text_sensor != nullptr){
      this->last_event_usage_text_sensor->publish_state(usage);
    }
    ESP_LOGI(TAG, "HID event: usage: %s, value: %" PRId32, usage.c_str(), value.value);
  }

  delete[] data;
}

void BLEClientHID::register_last_event_value_sensor(
    sensor::Sensor *last_event_value_sensor) {
  this->last_event_value_sensor = last_event_value_sensor;
}

void BLEClientHID::register_battery_sensor(sensor::Sensor *battery_sensor) {
  this->battery_sensor = battery_sensor;
}

void BLEClientHID::register_last_event_usage_text_sensor(
    text_sensor::TextSensor *last_event_usage_text_sensor) {
  this->last_event_usage_text_sensor = last_event_usage_text_sensor;
}

void BLEClientHID::register_last_event_code_text_sensor(
    text_sensor::TextSensor *last_event_code_text_sensor) {
  this->last_event_code_text_sensor = last_event_code_text_sensor;
}

void BLEClientHID::schedule_read_char(
    ble_client::BLECharacteristic *characteristic) {
  if (characteristic != nullptr &&
      ((characteristic->properties & ESP_GATT_CHAR_PROP_BIT_READ) != 0)) {
    if (esp_ble_gattc_read_char(
            this->parent()->get_gattc_if(), this->parent()->get_conn_id(),
            characteristic->handle, ESP_GATT_AUTH_REQ_NO_MITM) != ESP_OK) {
      ESP_LOGW(TAG, "read_char failed");
    }
    this->handles_to_read.insert(
        std::make_pair(characteristic->handle, nullptr));
    return;
  }
  ESP_LOGW(TAG, "characteristic not found");
}

uint8_t *BLEClientHID::parse_characteristic_data(
    ble_client::BLEService *service, uint16_t uuid) {
  using namespace ble_client;
  BLECharacteristic *characteristic = service->get_characteristic(uuid);
  if (characteristic == nullptr) {
    ESP_LOGD(TAG, "No characteristic with uuid %#X found on device", uuid);
    return nullptr;
  }
  auto it = handles_to_read.find(characteristic->handle);
  if (it != handles_to_read.end() && it->second != nullptr) {
    ESP_LOGD(
        TAG,
        "Characteristic parsed for uuid %#X and handle %#X starts with %#X",
        uuid, characteristic->handle,
        *(it->second->value_));
    return it->second->value_;
  }
  ESP_LOGD(TAG,
           "Characteristic with uuid %#X and handle %#X not stored in "
           "handles_to_read",
           uuid, characteristic->handle);
  return nullptr;
}

void BLEClientHID::configure_hid_client() {
  using namespace ble_client;
  BLEService *device_info_service =
      this->parent()->get_service(ESP_GATT_UUID_DEVICE_INFO_SVC);
  BLEService *hid_service = this->parent()->get_service(ESP_GATT_UUID_HID_SVC);
  BLEService *generic_access_service = this->parent()->get_service(0x1800);

  if (generic_access_service != nullptr) {
    uint8_t *t_device_name = this->parse_characteristic_data(
        generic_access_service, ESP_GATT_UUID_GAP_DEVICE_NAME);
    if (t_device_name != nullptr) {
      this->device_name = (const char *)t_device_name;
    } else {
      this->device_name = "Generic";
    }
  }
  if (device_info_service != nullptr) {
    BLECharacteristic *pnp_id_char =
        device_info_service->get_characteristic(ESP_GATT_UUID_PNP_ID);
    GATTReadData *pnp_data = nullptr;
    if (pnp_id_char != nullptr) {
      auto pnp_it = this->handles_to_read.find(pnp_id_char->handle);
      if (pnp_it != this->handles_to_read.end())
        pnp_data = pnp_it->second;
    }
    if (pnp_data != nullptr && pnp_data->value_len_ >= 7) {
      uint8_t *rdata = pnp_data->value_;
      this->vendor_id = *((uint16_t *)&rdata[1]);
      this->product_id = *((uint16_t *)&rdata[3]);
      this->version = *((uint16_t *)&rdata[5]);
    } else {
      ESP_LOGW(TAG,
               "PnP ID not available - skipping vendor/product/version info");
    }

    uint8_t *t_manufacturer = this->parse_characteristic_data(
        device_info_service, ESP_GATT_UUID_MANU_NAME);
    if (t_manufacturer != nullptr) {
      this->manufacturer = (const char *)t_manufacturer;
    } else {
      this->manufacturer = "Generic";
    }

    uint8_t *t_serial = this->parse_characteristic_data(
        device_info_service, ESP_GATT_UUID_SERIAL_NUMBER_STR);
    if (t_serial != nullptr) {
      this->serial_number = (const char *)t_serial;
    } else {
      this->serial_number = "000000";
    }
  }

  bool ok = false;
  if (hid_service != nullptr) {
    BLECharacteristic *hid_report_map_char =
        hid_service->get_characteristic(ESP_GATT_UUID_HID_REPORT_MAP);
    GATTReadData *report_map_data = nullptr;
    if (hid_report_map_char != nullptr) {
      auto rm_it = this->handles_to_read.find(hid_report_map_char->handle);
      if (rm_it != this->handles_to_read.end())
        report_map_data = rm_it->second;
    }
    if (report_map_data != nullptr) {
      ESP_LOGD(TAG, "Parse HID Report Map");
      HIDReportMap::esp_logd_report_map(report_map_data->value_,
                                        report_map_data->value_len_);
      HIDReportMap *new_map = HIDReportMap::parse_report_map_data(
          report_map_data->value_, report_map_data->value_len_);
      ESP_LOGD(TAG, "Parse HID Report Map Done");
      if (new_map != nullptr) {
        delete this->hid_report_map;
        this->hid_report_map = new_map;
        this->handle_report_id.clear();
        for (BLECharacteristic *hid_char : hid_service->characteristics) {
          if (hid_char->uuid.get_uuid().uuid.uuid16 != ESP_GATT_UUID_HID_REPORT) {
            continue;
          }
          BLEDescriptor *rpt_ref_desc =
              hid_char->get_descriptor(ESP_GATT_UUID_RPT_REF_DESCR);
          if (rpt_ref_desc == nullptr) {
            continue;
          }
          auto rref_it = this->handles_to_read.find(rpt_ref_desc->handle);
          if (rref_it != this->handles_to_read.end() &&
              rref_it->second != nullptr && rref_it->second->value_len_ >= 1) {
            this->handle_report_id[hid_char->handle] = rref_it->second->value_[0];
            ESP_LOGD(TAG, "Report ID for handle %d is %d", hid_char->handle,
                     rref_it->second->value_[0]);
          } else {
            ESP_LOGW(TAG,
                     "Report Reference descriptor for handle %d not read - "
                     "skipping report id mapping",
                     hid_char->handle);
          }
        }
        ok = true;
      } else {
        ESP_LOGW(TAG, "HID Report Map could not be parsed");
      }
    } else {
      ESP_LOGW(TAG,
               "HID Report Map characteristic not available - cannot configure "
               "HID client");
    }
  }

  if (generic_access_service != nullptr) {
    uint8_t *t_conn_params = this->parse_characteristic_data(generic_access_service, ESP_GATT_UUID_GAP_PREF_CONN_PARAM);
    if (t_conn_params != nullptr) {
      this->preferred_conn_params.min_int = t_conn_params[0] | (t_conn_params[1] << 8);
      this->preferred_conn_params.max_int = t_conn_params[2] | (t_conn_params[3] << 8);
      this->preferred_conn_params.latency = t_conn_params[4] | (t_conn_params[5] << 8);
      this->preferred_conn_params.timeout = t_conn_params[6] | (t_conn_params[7] << 8);
      memcpy(this->preferred_conn_params.bda, this->parent()->get_remote_bda(), 6);
      this->has_preferred_conn_params_ = true;
      ESP_LOGI(TAG, "Got preferred connection paramters: interval: %.2f - %.2f ms, latency: %u, timeout: %.1f ms", preferred_conn_params.min_int * 1.25f, preferred_conn_params.max_int * 1.25f, preferred_conn_params.latency, preferred_conn_params.timeout*10.f);
    }
  }

  // delete read data:
  for (auto &kv : this->handles_to_read) {
    delete kv.second;
  }
  this->handles_to_read.clear();

  if (!ok) {
    this->hid_state = HIDState::NO_HID_SERVICE;
    this->status_set_warning("HID report map unavailable");
    this->early_reports_.clear();
    return;
  }

  // Remember what we learned so the next reconnect can skip all of this.
  uint16_t bat_handle = 0;
  this->collect_notify_handles_(this->cached_notify_handles_, bat_handle);
  this->cache_valid_ = true;

  // Replay the input reports that arrived while the map was being parsed.
  if (!this->early_reports_.empty()) {
    ESP_LOGD(TAG, "Replaying %u buffered HID reports", (unsigned) this->early_reports_.size());
    std::vector<EarlyReport> pending;
    pending.swap(this->early_reports_);
    for (auto &report : pending) {
      this->process_input_report_(report.handle, report.value.data(), report.value.size());
    }
  }

  this->hid_state = HIDState::NOTIFICATIONS_REGISTERING;
  if (this->notify_registered_) {
    this->on_notifications_ready_();
  }
}

}  // namespace ble_client_hid
}  // namespace esphome
#endif
