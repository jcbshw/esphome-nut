#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

namespace esphome {
namespace ups_hid {

/**
 * Parsed field from a USB HID Report Descriptor (HID 1.11 / Power Device Class 1.1).
 */
struct HidField {
  uint8_t report_id{0};
  uint8_t report_type{0};        // HID_REPORT_TYPE_INPUT (1), OUTPUT (2), FEATURE (3)
  uint16_t bit_offset{0};        // Bit offset within report payload (excluding report_id byte)
  uint8_t bit_size{0};           // Width in bits (1..32)
  bool is_signed{false};
  uint32_t unit{0};              // HID Unit item value
  int8_t unit_exponent{0};       // Signed 4-bit exponent (-8..+7)
  int32_t logical_min{0};
  int32_t logical_max{0};
  int32_t physical_min{0};
  int32_t physical_max{0};
  bool has_physical{false};
  std::vector<uint32_t> path;    // Full usage path: [collection..., leaf_usage], each (page<<16)|usage

  uint32_t leaf_usage() const {
    return path.empty() ? 0 : path.back();
  }

  // Returns true if the usage path ends with the given suffix of usages.
  bool ends_with(std::initializer_list<uint32_t> suffix) const;

  // Returns true if the usage path contains `ancestor` anywhere before the leaf and ends with `leaf`.
  bool matches_context(uint32_t ancestor, uint32_t leaf) const;
};

/**
 * Lightweight USB HID Report Descriptor parser for UPS Power Device Class devices.
 */
class HidDescriptorParser {
 public:
  bool parse(const uint8_t *data, size_t len);
  void clear() { fields_.clear(); }
  bool empty() const { return fields_.empty(); }
  const std::vector<HidField> &fields() const { return fields_; }

  // Find first field matching an exact path suffix (optionally preferring Feature or Input).
  const HidField *find_by_suffix(std::initializer_list<uint32_t> suffix,
                                 uint8_t preferred_type = 0) const;

  // Find first field whose path contains `ancestor` and whose leaf is `leaf`.
  const HidField *find_by_context(uint32_t ancestor, uint32_t leaf,
                                  uint8_t preferred_type = 0) const;

  // Extract raw integer value from a received HID report buffer (which includes report_id at byte 0).
  static bool extract_raw(const HidField &field, const uint8_t *report_buf, size_t report_len, int32_t &out_raw);

  // Convert raw value to scaled physical float using HID Unit and Unit Exponent (PDC v1.1).
  static float to_physical(const HidField &field, int32_t raw);

  // Convert a HID temperature value to Celsius (handles Kelvin unit 0x00010001 automatically).
  static float to_celsius(const HidField &field, int32_t raw);

  // Decode HID Power Device packed date: (year - 1980) << 9 | month << 5 | day -> "YYYY-MM-DD".
  static std::string decode_hid_date(uint16_t raw_date);

  // Format a usage path for debug logging (e.g. "840004.84001A.840030").
  static std::string format_path(const std::vector<uint32_t> &path);

  // Log all parsed fields at DEBUG level.
  void log_fields(const char *tag) const;

 private:
  std::vector<HidField> fields_;
};

}  // namespace ups_hid
}  // namespace esphome
