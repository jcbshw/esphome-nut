#pragma once

#include "ups_hid.h"
#include "hid_descriptor.h"
#include <map>

namespace esphome {
namespace ups_hid {

// APC HID Protocol implementation for modern APC UPS devices
class ApcHidProtocol : public UpsProtocolBase {
public:
  // Public struct for use by report parsers
  struct HidReport {
    uint8_t report_id;
    std::vector<uint8_t> data;
    
    HidReport() : report_id(0) {}
  };
  
  explicit ApcHidProtocol(UpsHidComponent *parent);
  
  bool detect() override;
  bool initialize() override;
  bool read_data(UpsData &data) override;
  DeviceInfo::DetectedProtocol get_protocol_type() const override { return DeviceInfo::PROTOCOL_APC_HID; }
  std::string get_protocol_name() const override { return "APC HID Protocol"; }
  
  // Beeper control methods
  bool beeper_enable() override;
  bool beeper_disable() override;
  bool beeper_mute() override;
  bool beeper_test() override;
  
  // UPS and battery test methods
  bool start_battery_test_quick() override;
  bool start_battery_test_deep() override;
  bool stop_battery_test() override;
  bool start_ups_test() override;
  bool stop_ups_test() override;
  
  // Timer polling for real-time countdown
  bool read_timer_data(UpsData &data) override;
  
  // Delay configuration methods
  bool set_shutdown_delay(int seconds) override;
  bool set_start_delay(int seconds) override;
  bool set_reboot_delay(int seconds) override;

private:

  bool init_hid_communication();
  bool read_hid_report(uint8_t report_id, HidReport &report, bool feature_first = false);
  bool write_hid_report(const HidReport &report);
  bool read_smart_ups_reports(UpsData &data);
  void apply_smart_present_status(const HidReport &report, UpsData &data);
  void note_product_layout(const std::string &product);

  // Dynamic HID Report Descriptor driven reading
  struct DescriptorMap {
    // Power / Input
    const HidField *input_voltage{nullptr};
    const HidField *input_voltage_nominal{nullptr};
    const HidField *input_frequency{nullptr};
    const HidField *input_transfer_low{nullptr};
    const HidField *input_transfer_high{nullptr};
    const HidField *input_sensitivity{nullptr};
    const HidField *line_fail_cause{nullptr};

    // Power / Output
    const HidField *output_voltage{nullptr};
    const HidField *output_voltage_nominal{nullptr};
    const HidField *output_frequency{nullptr};
    const HidField *load_percent{nullptr};
    const HidField *realpower_nominal{nullptr};
    const HidField *apparent_power_nominal{nullptr};

    // Battery & Thermal
    const HidField *battery_level{nullptr};
    const HidField *battery_runtime{nullptr};
    const HidField *battery_runtime_alt{nullptr};
    const HidField *battery_runtime_low{nullptr};
    const HidField *battery_voltage{nullptr};
    const HidField *battery_voltage_nominal{nullptr};
    const HidField *battery_temperature{nullptr};
    const HidField *battery_charge_low{nullptr};
    const HidField *battery_charge_warning{nullptr};
    const HidField *battery_mfr_date{nullptr};
    const HidField *battery_chemistry{nullptr};

    // Device / Config / Test / Timers
    const HidField *ups_mfr_date{nullptr};
    const HidField *audible_alarm{nullptr};
    const HidField *battery_test{nullptr};
    const HidField *delay_shutdown{nullptr};
    const HidField *delay_reboot{nullptr};
    const HidField *delay_startup{nullptr};
    const HidField *i_manufacturer{nullptr};
    const HidField *i_product{nullptr};
    const HidField *i_serial{nullptr};

    // PresentStatus bitfields (may span multiple reports, e.g., PowerSummary + PowerConverter)
    std::vector<const HidField *> flag_charging;
    std::vector<const HidField *> flag_discharging;
    std::vector<const HidField *> flag_ac_present;
    std::vector<const HidField *> flag_battery_present;
    std::vector<const HidField *> flag_below_capacity;
    std::vector<const HidField *> flag_shutdown_imminent;
    std::vector<const HidField *> flag_need_replacement;
    std::vector<const HidField *> flag_overload;
    std::vector<const HidField *> flag_buck;
    std::vector<const HidField *> flag_boost;
    std::vector<const HidField *> flag_internal_failure;

    bool has_core_fields() const {
      return battery_level != nullptr &&
             (input_voltage != nullptr || output_voltage != nullptr || load_percent != nullptr);
    }
  };

  bool load_hid_descriptor();
  void build_descriptor_map();
  bool read_data_via_descriptor(UpsData &data);
  const HidReport *get_cached_report(std::map<uint16_t, HidReport> &cache,
                                     uint8_t report_type, uint8_t report_id);
  bool read_field_raw(std::map<uint16_t, HidReport> &cache,
                      const HidField *field, int32_t &raw_out);
  bool read_field_physical(std::map<uint16_t, HidReport> &cache,
                           const HidField *field, float &val_out);
  bool read_flag_any(std::map<uint16_t, HidReport> &cache,
                     const std::vector<const HidField *> &fields,
                     bool &any_read);
  void read_usb_strings_and_firmware(UpsData &data, std::map<uint16_t, HidReport> &cache);

  HidDescriptorParser hid_desc_;
  DescriptorMap desc_map_;
  bool descriptor_attempted_{false};
  bool descriptor_loaded_{false};
  uint32_t descriptor_poll_count_{0};

  // Cached static/config values (re-applied to UpsData on each poll and refreshed periodically)
  struct StaticCache {
    bool populated{false};
    std::string manufacturer;
    std::string model;
    std::string serial_number;
    std::string firmware_version;
    std::string firmware_aux;
    std::string ups_mfr_date;
    std::string battery_mfr_date;
    std::string battery_type;
    float input_voltage_nominal{NAN};
    float output_voltage_nominal{NAN};
    float battery_voltage_nominal{NAN};
    float input_transfer_low{NAN};
    float input_transfer_high{NAN};
    float realpower_nominal{NAN};
    float apparent_power_nominal{NAN};
    float battery_charge_low{NAN};
    float battery_charge_warning{NAN};
    float battery_runtime_low{NAN};
    std::string input_sensitivity;
  } static_cache_;

  // -1 unknown, 0 Back-UPS ES report map, 1 classic Smart-UPS HID report map
  int hid_layout_{-1};
  bool smart_status_applied_{false};
  
  void parse_status_report(const HidReport &report, UpsData &data);
  void parse_battery_report(const HidReport &report, UpsData &data);
  void parse_voltage_report(const HidReport &report, UpsData &data);
  void parse_power_report(const HidReport &report, UpsData &data);
  
  // NUT-compatible parsers
  void parse_power_summary_report(const HidReport &report, UpsData &data);
  void parse_present_status_report(const HidReport &report, UpsData &data);
  void parse_apc_status_report(const HidReport &report, UpsData &data);
  void parse_input_voltage_report(const HidReport &report, UpsData &data);
  void parse_load_report(const HidReport &report, UpsData &data);
  void read_device_info();
  void parse_device_info_report(const HidReport &report);
  void log_raw_data(const uint8_t* buffer, size_t buffer_len);
  
  // Device information parsing
  void read_device_information(UpsData &data);
  void parse_serial_number_report(const HidReport &report, UpsData &data);
  void parse_firmware_version_report(const HidReport &report, UpsData &data);
  void parse_beeper_status_report(const HidReport &report, UpsData &data);
  void parse_input_sensitivity_report(const HidReport &report, UpsData &data);
  
  // Missing dynamic values from NUT analysis
  void read_missing_dynamic_values(UpsData &data);
  void parse_battery_voltage_nominal_report(const HidReport &report, UpsData &data);
  void parse_battery_voltage_actual_report(const HidReport &report, UpsData &data);
  void parse_input_voltage_nominal_report(const HidReport &report, UpsData &data);
  void parse_input_transfer_limits_report(const HidReport &report, UpsData &data);
  void parse_battery_runtime_low_report(const HidReport &report, UpsData &data);
  void parse_manufacture_date_report(const HidReport &report, UpsData &data, bool is_battery);
  void parse_ups_delay_shutdown_report(const HidReport &report, UpsData &data);
  void parse_ups_delay_reboot_report(const HidReport &report, UpsData &data);
  void parse_battery_charge_threshold_report(const HidReport &report, UpsData &data, bool is_low_threshold);
  void parse_battery_chemistry_report(const HidReport &report, UpsData &data);
  void parse_test_result_report(const HidReport &report, UpsData &data);
  std::string convert_apc_date(uint16_t date_value);
  
  // Device model detection and configuration
  void detect_nominal_power_rating(const std::string& model_name, UpsData &data);
  
  // Frequency reading methods
  void read_frequency_data(UpsData &data);
  float parse_frequency_from_report(const HidReport &report);
};

} // namespace ups_hid
} // namespace esphome