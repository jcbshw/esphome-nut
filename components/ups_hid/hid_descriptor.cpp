#include "hid_descriptor.h"
#include "constants_hid.h"
#include "esphome/core/log.h"
#include <cmath>
#include <cstdio>
#include <map>

namespace esphome {
namespace ups_hid {

bool HidField::ends_with(std::initializer_list<uint32_t> suffix) const {
  if (path.size() < suffix.size()) {
    return false;
  }
  size_t start = path.size() - suffix.size();
  size_t idx = 0;
  for (uint32_t u : suffix) {
    if (path[start + idx] != u) {
      return false;
    }
    idx++;
  }
  return true;
}

bool HidField::matches_context(uint32_t ancestor, uint32_t leaf) const {
  if (path.size() < 2 || path.back() != leaf) {
    return false;
  }
  for (size_t i = 0; i + 1 < path.size(); i++) {
    if (path[i] == ancestor) {
      return true;
    }
  }
  return false;
}

namespace {

struct GlobalState {
  uint16_t usage_page{0};
  int32_t logical_min{0};
  int32_t logical_max{0};
  int32_t physical_min{0};
  int32_t physical_max{0};
  bool has_physical{false};
  uint32_t unit{0};
  int8_t unit_exponent{0};
  uint32_t report_size{0};
  uint32_t report_count{0};
  uint8_t report_id{0};
};

struct LocalState {
  std::vector<uint32_t> usages;
  uint32_t usage_min{0};
  uint32_t usage_max{0};
  bool has_usage_min{false};
  bool has_usage_max{false};

  void reset() {
    usages.clear();
    usage_min = 0;
    usage_max = 0;
    has_usage_min = false;
    has_usage_max = false;
  }
};

uint32_t read_u32_le(const uint8_t *p, uint8_t size) {
  uint32_t v = 0;
  for (uint8_t i = 0; i < size; i++) {
    v |= static_cast<uint32_t>(p[i]) << (8 * i);
  }
  return v;
}

int32_t read_s32_le(const uint8_t *p, uint8_t size) {
  uint32_t v = read_u32_le(p, size);
  if (size == 1 && (v & 0x80U)) {
    v |= 0xFFFFFF00U;
  } else if (size == 2 && (v & 0x8000U)) {
    v |= 0xFFFF0000U;
  }
  return static_cast<int32_t>(v);
}

int8_t decode_unit_exponent(uint32_t raw) {
  uint8_t nibble = static_cast<uint8_t>(raw & 0x0FU);
  return (nibble >= 8) ? static_cast<int8_t>(nibble - 16) : static_cast<int8_t>(nibble);
}

// Base exponent offset for USB HID Power Device Class v1.1 SI units.
// Voltage (0x00F0D121) and Power (0x0000D121) have SI base 10^-7 (cm^2 * g / s^3),
// so a descriptor exponent of 7 corresponds to 1 V / 1 W, 6 -> 0.1 V, 5 -> 0.01 V.
int8_t hid_unit_base_exponent(uint32_t unit) {
  if (unit == 0x00F0D121U || unit == 0x0000D121U) {
    return 7;
  }
  return 0;
}

}  // namespace

bool HidDescriptorParser::parse(const uint8_t *data, size_t len) {
  fields_.clear();
  if (!data || len == 0) {
    return false;
  }

  GlobalState global{};
  std::vector<GlobalState> global_stack;
  LocalState local{};
  std::vector<uint32_t> collection_path;
  // Track current bit offset per (report_type, report_id)
  std::map<uint16_t, uint16_t> bit_offsets;

  size_t pos = 0;
  while (pos < len) {
    uint8_t prefix = data[pos++];

    // Long item (0xFE)
    if (prefix == 0xFE) {
      if (pos + 2 > len) {
        break;
      }
      uint8_t data_size = data[pos];
      pos += 2 + data_size;
      continue;
    }

    uint8_t size_code = prefix & 0x03;
    uint8_t item_size = (size_code == 3) ? 4 : size_code;
    uint8_t item_type = (prefix >> 2) & 0x03;  // 0=Main, 1=Global, 2=Local
    uint8_t item_tag = (prefix >> 4) & 0x0F;

    if (pos + item_size > len) {
      break;
    }
    const uint8_t *payload = data + pos;
    pos += item_size;

    uint32_t uval = read_u32_le(payload, item_size);
    int32_t sval = read_s32_le(payload, item_size);

    if (item_type == 1) {
      // Global items
      switch (item_tag) {
        case 0x0:  // Usage Page
          global.usage_page = static_cast<uint16_t>(uval & 0xFFFFU);
          break;
        case 0x1:  // Logical Minimum
          global.logical_min = sval;
          break;
        case 0x2:  // Logical Maximum
          global.logical_max = (global.logical_min < 0) ? sval : static_cast<int32_t>(uval);
          break;
        case 0x3:  // Physical Minimum
          global.physical_min = sval;
          global.has_physical = true;
          break;
        case 0x4:  // Physical Maximum
          global.physical_max = sval;
          global.has_physical = true;
          break;
        case 0x5:  // Unit Exponent
          global.unit_exponent = decode_unit_exponent(uval);
          break;
        case 0x6:  // Unit
          global.unit = uval;
          break;
        case 0x7:  // Report Size
          global.report_size = uval;
          break;
        case 0x8:  // Report ID
          global.report_id = static_cast<uint8_t>(uval & 0xFFU);
          break;
        case 0x9:  // Report Count
          global.report_count = uval;
          break;
        case 0xA:  // Push
          global_stack.push_back(global);
          break;
        case 0xB:  // Pop
          if (!global_stack.empty()) {
            global = global_stack.back();
            global_stack.pop_back();
          }
          break;
        default:
          break;
      }
    } else if (item_type == 2) {
      // Local items
      uint32_t full_usage = (item_size == 4) ? uval : ((static_cast<uint32_t>(global.usage_page) << 16) | (uval & 0xFFFFU));
      switch (item_tag) {
        case 0x0:  // Usage
          local.usages.push_back(full_usage);
          break;
        case 0x1:  // Usage Minimum
          local.usage_min = full_usage;
          local.has_usage_min = true;
          break;
        case 0x2:  // Usage Maximum
          local.usage_max = full_usage;
          local.has_usage_max = true;
          break;
        default:
          break;
      }
    } else if (item_type == 0) {
      // Main items
      if (item_tag == 0xA) {
        // Collection
        uint32_t col_usage = local.usages.empty() ? 0 : local.usages.back();
        collection_path.push_back(col_usage);
      } else if (item_tag == 0xC) {
        // End Collection
        if (!collection_path.empty()) {
          collection_path.pop_back();
        }
      } else if (item_tag == 0x8 || item_tag == 0x9 || item_tag == 0xB) {
        // Input (0x8), Output (0x9), Feature (0xB)
        uint8_t report_type = (item_tag == 0x8) ? HID_REPORT_TYPE_INPUT
                            : (item_tag == 0x9) ? HID_REPORT_TYPE_OUTPUT
                                                : HID_REPORT_TYPE_FEATURE;
        uint16_t key = (static_cast<uint16_t>(report_type) << 8) | global.report_id;
        uint16_t &bit_offset = bit_offsets[key];

        bool is_constant = (uval & 0x01U) != 0;
        if (is_constant || global.report_size == 0 || global.report_count == 0) {
          bit_offset += static_cast<uint16_t>(global.report_size * global.report_count);
        } else {
          for (uint32_t i = 0; i < global.report_count; i++) {
            uint32_t field_usage = 0;
            if (!local.usages.empty()) {
              field_usage = (i < local.usages.size()) ? local.usages[i] : local.usages.back();
            } else if (local.has_usage_min) {
              field_usage = local.usage_min + i;
              if (local.has_usage_max && field_usage > local.usage_max) {
                field_usage = local.usage_max;
              }
            }

            if (field_usage != 0 && global.report_size <= 32) {
              HidField f{};
              f.report_id = global.report_id;
              f.report_type = report_type;
              f.bit_offset = bit_offset;
              f.bit_size = static_cast<uint8_t>(global.report_size);
              f.is_signed = (global.logical_min < 0);
              f.unit = global.unit;
              f.unit_exponent = global.unit_exponent;
              f.logical_min = global.logical_min;
              f.logical_max = global.logical_max;
              f.physical_min = global.physical_min;
              f.physical_max = global.physical_max;
              f.has_physical = global.has_physical;
              f.path.reserve(collection_path.size() + 1);
              for (uint32_t c : collection_path) {
                if (c != 0) {
                  f.path.push_back(c);
                }
              }
              f.path.push_back(field_usage);
              fields_.push_back(std::move(f));
            }
            bit_offset += static_cast<uint16_t>(global.report_size);
          }
        }
      }
      local.reset();
    }
  }

  return !fields_.empty();
}

const HidField *HidDescriptorParser::find_by_suffix(std::initializer_list<uint32_t> suffix,
                                                    uint8_t preferred_type) const {
  const HidField *fallback = nullptr;
  for (const auto &f : fields_) {
    if (f.ends_with(suffix)) {
      if (preferred_type == 0 || f.report_type == preferred_type) {
        return &f;
      }
      if (!fallback) {
        fallback = &f;
      }
    }
  }
  return fallback;
}

const HidField *HidDescriptorParser::find_by_context(uint32_t ancestor, uint32_t leaf,
                                                     uint8_t preferred_type) const {
  const HidField *fallback = nullptr;
  for (const auto &f : fields_) {
    if (f.matches_context(ancestor, leaf)) {
      if (preferred_type == 0 || f.report_type == preferred_type) {
        return &f;
      }
      if (!fallback) {
        fallback = &f;
      }
    }
  }
  return fallback;
}

bool HidDescriptorParser::extract_raw(const HidField &field, const uint8_t *report_buf,
                                      size_t report_len, int32_t &out_raw) {
  if (!report_buf || report_len == 0 || field.bit_size == 0 || field.bit_size > 32) {
    return false;
  }

  // Skip leading report ID byte when present
  const uint8_t *payload = report_buf;
  size_t payload_len = report_len;
  if (field.report_id != 0) {
    if (report_len < 2 || report_buf[0] != field.report_id) {
      return false;
    }
    payload = report_buf + 1;
    payload_len = report_len - 1;
  }

  size_t end_bit = static_cast<size_t>(field.bit_offset) + field.bit_size;
  if (end_bit > payload_len * 8) {
    return false;
  }

  uint32_t raw = 0;
  for (uint8_t i = 0; i < field.bit_size; i++) {
    size_t bit_idx = field.bit_offset + i;
    uint8_t byte_val = payload[bit_idx / 8];
    if ((byte_val >> (bit_idx % 8)) & 0x01U) {
      raw |= (1U << i);
    }
  }

  if (field.is_signed && field.bit_size < 32) {
    uint32_t sign_bit = 1U << (field.bit_size - 1);
    if (raw & sign_bit) {
      raw |= ~(sign_bit - 1U);
    }
  }

  out_raw = static_cast<int32_t>(raw);
  return true;
}

float HidDescriptorParser::to_physical(const HidField &field, int32_t raw) {
  double val = static_cast<double>(raw);
  if (field.has_physical && field.physical_max != field.physical_min &&
      field.logical_max != field.logical_min &&
      (field.physical_min != field.logical_min || field.physical_max != field.logical_max)) {
    double log_range = static_cast<double>(field.logical_max) - static_cast<double>(field.logical_min);
    double phys_range = static_cast<double>(field.physical_max) - static_cast<double>(field.physical_min);
    val = static_cast<double>(field.physical_min) +
          (static_cast<double>(raw) - static_cast<double>(field.logical_min)) * (phys_range / log_range);
  }

  int eff_exp = static_cast<int>(field.unit_exponent) - static_cast<int>(hid_unit_base_exponent(field.unit));
  if (eff_exp != 0) {
    val *= std::pow(10.0, static_cast<double>(eff_exp));
  }
  return static_cast<float>(val);
}

float HidDescriptorParser::to_celsius(const HidField &field, int32_t raw) {
  float val = to_physical(field, raw);
  // HID SI Temperature unit is Kelvin (0x00010001). Also guard against Kelvin values without unit.
  if (field.unit == 0x00010001U || val > 200.0f) {
    val -= 273.15f;
  }
  return val;
}

std::string HidDescriptorParser::decode_hid_date(uint16_t raw_date) {
  if (raw_date == 0 || raw_date == 0xFFFF) {
    return "";
  }
  uint16_t year = 1980 + ((raw_date >> 9) & 0x7F);
  uint8_t month = (raw_date >> 5) & 0x0F;
  uint8_t day = raw_date & 0x1F;
  if (month < 1 || month > 12 || day < 1 || day > 31) {
    return "";
  }
  char buf[16];
  snprintf(buf, sizeof(buf), "%04u-%02u-%02u", year, month, day);
  return std::string(buf);
}

std::string HidDescriptorParser::format_path(const std::vector<uint32_t> &path) {
  std::string out;
  char buf[16];
  for (size_t i = 0; i < path.size(); i++) {
    if (i > 0) out += ".";
    snprintf(buf, sizeof(buf), "%08X", static_cast<unsigned int>(path[i]));
    out += buf;
  }
  return out;
}

void HidDescriptorParser::log_fields(const char *tag) const {
  ESP_LOGI(tag, "HID Report Descriptor parsed: %zu fields", fields_.size());
  for (const auto &f : fields_) {
    const char *tname = (f.report_type == HID_REPORT_TYPE_INPUT) ? "IN"
                      : (f.report_type == HID_REPORT_TYPE_FEATURE) ? "FEAT"
                      : "OUT";
    ESP_LOGD(tag, "  ID=0x%02X %-4s bit=%u:%u %s unit=0x%08X exp=%d path=%s",
             f.report_id, tname, f.bit_offset, f.bit_size,
             f.is_signed ? "S" : "U", static_cast<unsigned int>(f.unit), f.unit_exponent,
             format_path(f.path).c_str());
  }
}

}  // namespace ups_hid
}  // namespace esphome
