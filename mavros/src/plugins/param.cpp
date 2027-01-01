/*
 * Copyright 2014,2015,2016,2021 Vladimir Ermakov.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief Parameter plugin
 * @file param.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup plugin
 * @{
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <limits>
#include <string>
#include <set>
#include <unordered_map>
#include <list>
#include <memory>
#include <vector>

#include "rcpputils/asserts.hpp"
#include "mavros/mavros_uas.hpp"
#include "mavros/plugin.hpp"
#include "mavros/plugin_filter.hpp"

#include "mavros_msgs/srv/param_pull.hpp"
#include "mavros_msgs/srv/param_set_v2.hpp"
#include "mavros_msgs/msg/param_event.hpp"

namespace mavros
{
namespace std_plugins
{
using namespace std::placeholders;      // NOLINT
using namespace std::chrono_literals;   // NOLINT
using utils::enum_value;

// Copy from rclcpp/src/rclcpp/parameter_service_names.hpp
// They are not exposed to user's code.
namespace PSN
{
static constexpr const char * get_parameters = "~/get_parameters";
static constexpr const char * get_parameter_types = "~/get_parameter_types";
static constexpr const char * set_parameters = "~/set_parameters";
static constexpr const char * set_parameters_atomically = "~/set_parameters_atomically";
static constexpr const char * describe_parameters = "~/describe_parameters";
static constexpr const char * list_parameters = "~/list_parameters";

static constexpr const char * events = "/parameter_events";
}  // namespace PSN

/**
 * @brief Parameter storage
 *
 * Stores parameter value.
 *
 * APM uses:
 * - int8 (primary for bools)
 * - int16 ???
 * - int32 for int's
 * - real32 for float's
 *
 * PX4:
 * - int32 for int's
 * - real32 for float's
 *
 * So no reason to really use boost::any.
 * But feel free to fire an issue if your AP does not like it.
 *
 * Extended parameter protocol (PARAM_EXT_*) adds:
 * - int64, uint64 - stored as integer. ROS has no unsigned 64-bit type,
 *   so uint64 values above INT64_MAX wrap to negative ones.
 * - real64 - stored as double
 * - custom - a NUL-terminated UTF-8 text is stored as string,
 *   any other content as byte array of all 128 bytes.
 */
class Parameter
{
public:
  using MT = mavlink::common::MAV_PARAM_TYPE;
  using XT = mavlink::common::MAV_PARAM_EXT_TYPE;
  using PARAM_SET = mavlink::common::msg::PARAM_SET;
  using PARAM_EXT_SET = mavlink::common::msg::PARAM_EXT_SET;
  //! Value field of PARAM_EXT_VALUE, PARAM_EXT_SET and PARAM_EXT_ACK
  using ExtValue = std::array<char, 128>;

  rclcpp::Time stamp;
  std::string param_id;
  rclcpp::ParameterValue param_value;
  uint16_t param_index;
  uint16_t param_count;
  bool extended{false};   //!< read and written with PARAM_EXT_*
  uint8_t ext_type{0};    //!< MAV_PARAM_EXT_TYPE of extended parameter, 0 if unknown

  explicit Parameter(
    const std::string & param_id_,
    const uint16_t param_index_ = 0,
    const uint16_t param_count_ = 0,
    const rclcpp::ParameterValue & param_value_ = rclcpp::ParameterValue())
  : stamp{},
    param_id(param_id_),
    param_value(param_value_),
    param_index(param_index_),
    param_count(param_count_)
  {
  }

  explicit Parameter(const rclcpp::Parameter & param)
  : Parameter(param.get_name(), 0, 0, param.get_parameter_value())
  {
  }

  /**
   * Set value from PARAM_VALUE, byte-wise encoding (PX4).
   */
  void set_value(mavlink::common::msg::PARAM_VALUE & pmsg)
  {
    mavlink::mavlink_param_union_t uv;
    uv.param_float = pmsg.param_value;

    // #170 - copy union value to itermediate var
    int int_tmp;
    float float_tmp;

    switch (pmsg.param_type) {
      // [[[cog:
      // param_types = [ (s, 'float' if s == 'real32' else s) for s in (
      //     'int8', 'uint8',
      //     'int16', 'uint16',
      //     'int32', 'uint32',
      //     'real32',
      // )]
      // unsupported_types = ('int64', 'uint64', 'real64')
      //
      // for a, b in param_types:
      //     btype = 'int' if 'int' in b else b
      //     cog.outl(f"case enum_value(MT::{a.upper()}):")
      //     cog.outl(f"  {btype}_tmp = uv.param_{b};")
      //     cog.outl(f"  param_value = rclcpp::ParameterValue({btype}_tmp);")
      //     cog.outl(f"  break;")
      // ]]]
      case enum_value(MT::INT8):
        int_tmp = uv.param_int8;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT8):
        int_tmp = uv.param_uint8;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT16):
        int_tmp = uv.param_int16;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT16):
        int_tmp = uv.param_uint16;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT32):
        int_tmp = uv.param_int32;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT32):
        int_tmp = uv.param_uint32;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::REAL32):
        float_tmp = uv.param_float;
        param_value = rclcpp::ParameterValue(float_tmp);
        break;
      // [[[end]]] (sum: ngjPr0D9uG)

      default:
        RCLCPP_WARN(
          get_logger(), "PR: Unsupported param %.16s (%u/%u) type: %u",
          pmsg.param_id.data(), pmsg.param_index, pmsg.param_count, pmsg.param_type);
        param_value = rclcpp::ParameterValue();
    }
  }

  /**
   * Set value from PARAM_VALUE, C-cast encoding (ArduPilot).
   */
  void set_value_apm_quirk(mavlink::common::msg::PARAM_VALUE & pmsg)
  {
    int32_t int_tmp;
    float float_tmp;

    switch (pmsg.param_type) {
      // [[[cog:
      // for a, b in param_types:
      //     btype = 'int' if 'int' in b else b
      //     cog.outl(f"case enum_value(MT::{a.upper()}):")
      //     cog.outl(f"  {btype}_tmp = pmsg.param_value;")
      //     cog.outl(f"  param_value = rclcpp::ParameterValue({btype}_tmp);")
      //     cog.outl(f"  break;")
      // ]]]
      case enum_value(MT::INT8):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT8):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT16):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT16):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT32):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT32):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::REAL32):
        float_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(float_tmp);
        break;
      // [[[end]]] (sum: Xt7NCu7msn)

      default:
        RCLCPP_WARN(
          get_logger(),
          "PR: Unsupported param %.16s (%u/%u) type: %u",
          pmsg.param_id.data(), pmsg.param_index, pmsg.param_count, pmsg.param_type);
        param_value = rclcpp::ParameterValue();
    }
  }

  //! Make PARAM_SET message, byte-wise encoding. Set target ids manually!
  PARAM_SET to_param_set() const
  {
    mavlink::mavlink_param_union_t uv{};
    PARAM_SET ret{};

    mavlink::set_string(ret.param_id, param_id);

    switch (param_value.get_type()) {
      // [[[cog:
      // parameter_types = (
      //     ('PARAMETER_BOOL', 'uint8', 'bool'),
      //     ('PARAMETER_INTEGER', 'int32', 'int32_t'),
      //     ('PARAMETER_DOUBLE', 'real32', 'double'),
      // )
      //
      // for a, b, c in parameter_types:
      //     uvb = 'float' if 'real32' == b else b
      //     cog.outl(f"case rclcpp::{a}:")
      //     cog.outl(f"  uv.param_{uvb} = param_value.get<{c}>();")
      //     cog.outl(f"  ret.param_type = enum_value(MT::{b.upper()});")
      //     cog.outl(f"  break;")
      // ]]]
      case rclcpp::PARAMETER_BOOL:
        uv.param_uint8 = param_value.get<bool>();
        ret.param_type = enum_value(MT::UINT8);
        break;
      case rclcpp::PARAMETER_INTEGER:
        uv.param_int32 = param_value.get<int32_t>();
        ret.param_type = enum_value(MT::INT32);
        break;
      case rclcpp::PARAMETER_DOUBLE:
        uv.param_float = param_value.get<double>();
        ret.param_type = enum_value(MT::REAL32);
        break;
      // [[[end]]] (sum: XuDBw3vKM4)

      default:
        RCLCPP_WARN_STREAM(
          get_logger(),
          "PR: Unsupported ParameterValue type: " << rclcpp::to_string(param_value.get_type()));
    }

    ret.param_value = uv.param_float;
    return ret;
  }

  //! Make PARAM_SET message, C-cast encoding. Set target ids manually!
  PARAM_SET to_param_set_apm_qurk() const
  {
    PARAM_SET ret{};

    mavlink::set_string(ret.param_id, param_id);

    switch (param_value.get_type()) {
      // [[[cog:
      // for a, b, c in parameter_types:
      //     cog.outl(f"case rclcpp::{a}:")
      //     cog.outl(f"  ret.param_value = param_value.get<{c}>();")
      //     cog.outl(f"  ret.param_type = enum_value(MT::{b.upper()});")
      //     cog.outl(f"  break;")
      // ]]]
      case rclcpp::PARAMETER_BOOL:
        ret.param_value = param_value.get<bool>();
        ret.param_type = enum_value(MT::UINT8);
        break;
      case rclcpp::PARAMETER_INTEGER:
        ret.param_value = param_value.get<int32_t>();
        ret.param_type = enum_value(MT::INT32);
        break;
      case rclcpp::PARAMETER_DOUBLE:
        ret.param_value = param_value.get<double>();
        ret.param_type = enum_value(MT::REAL32);
        break;
      // [[[end]]] (sum: uoltULeOAH)

      default:
        RCLCPP_WARN_STREAM(
          get_logger(),
          "PR: Unsupported ParameterValue type: " << rclcpp::to_string(param_value.get_type()));
    }

    return ret;
  }

  //! Values of these types can only go by the extended protocol
  static bool needs_extended(const rclcpp::ParameterValue & value)
  {
    switch (value.get_type()) {
      case rclcpp::PARAMETER_STRING:
      case rclcpp::PARAMETER_BYTE_ARRAY:
        return true;
      case rclcpp::PARAMETER_INTEGER: {
          auto v = value.get<int64_t>();
          return v < std::numeric_limits<int32_t>::min() ||
                 v > std::numeric_limits<int32_t>::max();
        }
      default:
        return false;
    }
  }

  //! PARAM_SET can carry values of these types
  static bool is_classic_type(const rclcpp::ParameterValue & value)
  {
    switch (value.get_type()) {
      case rclcpp::PARAMETER_BOOL:
      case rclcpp::PARAMETER_INTEGER:
      case rclcpp::PARAMETER_DOUBLE:
        return true;
      default:
        return false;
    }
  }

  /**
   * Set the value requested for a classic parameter.
   *
   * The type of a known parameter is set by the device: an integer request
   * for a REAL32 parameter is sent as that real value.
   */
  void set_requested_value(const rclcpp::ParameterValue & value)
  {
    if (!extended && param_value.get_type() == rclcpp::PARAMETER_DOUBLE &&
      value.get_type() == rclcpp::PARAMETER_INTEGER)
    {
      param_value = rclcpp::ParameterValue(static_cast<double>(value.get<int64_t>()));
    } else {
      param_value = value;
    }
  }

  static const char * ext_type_name(uint8_t type)
  {
    switch (type) {
      case enum_value(XT::UINT8): return "UINT8";
      case enum_value(XT::INT8): return "INT8";
      case enum_value(XT::UINT16): return "UINT16";
      case enum_value(XT::INT16): return "INT16";
      case enum_value(XT::UINT32): return "UINT32";
      case enum_value(XT::INT32): return "INT32";
      case enum_value(XT::UINT64): return "UINT64";
      case enum_value(XT::INT64): return "INT64";
      case enum_value(XT::REAL32): return "REAL32";
      case enum_value(XT::REAL64): return "REAL64";
      case enum_value(XT::CUSTOM): return "CUSTOM";
      default: return "UNKNOWN";
    }
  }

  /**
   * Set value from PARAM_EXT_VALUE or PARAM_EXT_ACK.
   *
   * Values are encoded bytewise, little-endian, from the start of the field.
   */
  void set_value_ext(uint8_t type, const ExtValue & raw)
  {
    extended = true;
    ext_type = type;

    switch (type) {
      case enum_value(XT::UINT8): param_value = ext_load<uint8_t, int64_t>(raw); break;
      case enum_value(XT::INT8): param_value = ext_load<int8_t, int64_t>(raw); break;
      case enum_value(XT::UINT16): param_value = ext_load<uint16_t, int64_t>(raw); break;
      case enum_value(XT::INT16): param_value = ext_load<int16_t, int64_t>(raw); break;
      case enum_value(XT::UINT32): param_value = ext_load<uint32_t, int64_t>(raw); break;
      case enum_value(XT::INT32): param_value = ext_load<int32_t, int64_t>(raw); break;
      case enum_value(XT::UINT64): param_value = ext_load<uint64_t, int64_t>(raw); break;
      case enum_value(XT::INT64): param_value = ext_load<int64_t, int64_t>(raw); break;
      case enum_value(XT::REAL32): param_value = ext_load<float, double>(raw); break;
      case enum_value(XT::REAL64): param_value = ext_load<double, double>(raw); break;
      case enum_value(XT::CUSTOM): {
          const auto len = strnlen(raw.data(), raw.size());
          const bool zero_padded = std::all_of(
            raw.begin() + len, raw.end(), [](char c) {return c == '\0';});
          std::string text(raw.data(), len);

          if (zero_padded && is_utf8_text(text)) {
            param_value = rclcpp::ParameterValue(text);
          } else {
            param_value = rclcpp::ParameterValue(std::vector<uint8_t>(raw.begin(), raw.end()));
          }
          break;
        }

      default:
        RCLCPP_WARN(
          get_logger(), "PR: Unsupported extended param %s type: %u", param_id.c_str(), type);
        param_value = rclcpp::ParameterValue();
    }
  }

  /**
   * Make PARAM_EXT_SET message. Set target ids manually!
   *
   * The value is sent in the type the device reported for that parameter.
   * A parameter not known yet gets its type from the ROS value.
   *
   * @return false and the reason, if the value does not fit to that type
   */
  bool to_param_ext_set(PARAM_EXT_SET & ret, std::string & reason) const
  {
    const auto rtype = param_value.get_type();
    uint8_t type = ext_type;

    if (type == 0) {
      switch (rtype) {
        case rclcpp::PARAMETER_BOOL: type = enum_value(XT::UINT8); break;
        case rclcpp::PARAMETER_INTEGER: type = enum_value(XT::INT64); break;
        case rclcpp::PARAMETER_DOUBLE: type = enum_value(XT::REAL64); break;
        case rclcpp::PARAMETER_STRING:
        case rclcpp::PARAMETER_BYTE_ARRAY: type = enum_value(XT::CUSTOM); break;
        default: break;
      }
    }

    ret = PARAM_EXT_SET{};
    mavlink::set_string(ret.param_id, param_id);
    ret.param_type = type;

    const bool is_integer = rtype == rclcpp::PARAMETER_INTEGER || rtype == rclcpp::PARAMETER_BOOL;
    const bool is_number = is_integer || rtype == rclcpp::PARAMETER_DOUBLE;
    const int64_t int_value =
      rtype == rclcpp::PARAMETER_INTEGER ? param_value.get<int64_t>() :
      rtype == rclcpp::PARAMETER_BOOL ? param_value.get<bool>() : 0;
    const double real_value =
      rtype == rclcpp::PARAMETER_DOUBLE ? param_value.get<double>() : int_value;

    bool type_ok = false;
    bool range_ok = true;

    switch (type) {
      case enum_value(XT::UINT8):
        type_ok = is_integer;
        range_ok = ext_store_int<uint8_t>(ret.param_value, int_value);
        break;
      case enum_value(XT::INT8):
        type_ok = is_integer;
        range_ok = ext_store_int<int8_t>(ret.param_value, int_value);
        break;
      case enum_value(XT::UINT16):
        type_ok = is_integer;
        range_ok = ext_store_int<uint16_t>(ret.param_value, int_value);
        break;
      case enum_value(XT::INT16):
        type_ok = is_integer;
        range_ok = ext_store_int<int16_t>(ret.param_value, int_value);
        break;
      case enum_value(XT::UINT32):
        type_ok = is_integer;
        range_ok = ext_store_int<uint32_t>(ret.param_value, int_value);
        break;
      case enum_value(XT::INT32):
        type_ok = is_integer;
        range_ok = ext_store_int<int32_t>(ret.param_value, int_value);
        break;
      case enum_value(XT::UINT64):
        // values above INT64_MAX are given as negative ones, see set_value_ext()
        type_ok = is_integer;
        ext_store(ret.param_value, static_cast<uint64_t>(int_value));
        break;
      case enum_value(XT::INT64):
        type_ok = is_integer;
        ext_store(ret.param_value, int_value);
        break;
      case enum_value(XT::REAL32):
        type_ok = is_number;
        ext_store(ret.param_value, static_cast<float>(real_value));
        break;
      case enum_value(XT::REAL64):
        type_ok = is_number;
        ext_store(ret.param_value, real_value);
        break;
      case enum_value(XT::CUSTOM):
        if (rtype == rclcpp::PARAMETER_STRING) {
          const auto & text = param_value.get<std::string>();
          type_ok = true;
          range_ok = text.size() <= ret.param_value.size();
          if (range_ok) {
            std::memcpy(ret.param_value.data(), text.data(), text.size());
          }
        } else if (rtype == rclcpp::PARAMETER_BYTE_ARRAY) {
          const auto & bytes = param_value.get<std::vector<uint8_t>>();
          type_ok = true;
          range_ok = bytes.size() <= ret.param_value.size();
          if (range_ok) {
            std::memcpy(ret.param_value.data(), bytes.data(), bytes.size());
          }
        }
        break;
      default:
        break;
    }

    if (!type_ok) {
      reason = utils::format(
        "%s value can not be sent as PARAM_EXT type %s",
        rclcpp::to_string(rtype).c_str(), ext_type_name(type));
      return false;
    }
    if (!range_ok) {
      reason = utils::format("Value does not fit to PARAM_EXT type %s", ext_type_name(type));
      return false;
    }

    return true;
  }

  // for debugging
  std::string to_string() const
  {
    auto pv = rclcpp::to_string(param_value);
    return utils::format(
      "%s (%u/%u): %s",
      param_id.c_str(), param_index, param_count, pv.c_str());
  }

  mavros_msgs::msg::ParamEvent to_event_msg() const
  {
    mavros_msgs::msg::ParamEvent msg{};
    msg.header.stamp = stamp;
    msg.param_id = param_id;
    msg.value = param_value.to_value_msg();
    msg.param_index = param_index;
    msg.param_count = param_count;

    return msg;
  }

  rclcpp::Parameter to_rcl() const
  {
    return {param_id, param_value};
  }

  rcl_interfaces::msg::Parameter to_parameter_msg() const
  {
    return to_rcl().to_parameter_msg();
  }

  rcl_interfaces::msg::ParameterDescriptor to_descriptor() const
  {
    rcl_interfaces::msg::ParameterDescriptor msg{};
    msg.name = param_id;
    msg.type = param_value.get_type();
    msg.read_only = check_exclude_param_id(param_id);
    if (extended) {
      msg.description = utils::format("PARAM_EXT type %s", ext_type_name(ext_type));
    }
#ifndef USE_OLD_DECLARE_PARAMETER
    msg.dynamic_typing = true;
#endif

    return msg;
  }

  /**
   * Exclude these parameters from ~param/push
   */
  static bool check_exclude_param_id(const std::string & param_id)
  {
    static const std::set<std::string> exclude_ids{
      "_HASH_CHECK",
      "SYSID_SW_MREV",
      "SYS_NUM_RESETS",
      "ARSPD_OFFSET",
      "GND_ABS_PRESS",
      "GND_ABS_PRESS2",
      "GND_ABS_PRESS3",
      "STAT_BOOTCNT",
      "STAT_FLTTIME",
      "STAT_RESET",
      "STAT_RUNTIME",
      "GND_TEMP",
      "CMD_TOTAL",
      "CMD_INDEX",
      "LOG_LASTFILE",
      "MIS_TOTAL",
      "FENCE_TOTAL",
      "FORMAT_VERSION"
    };

    return exclude_ids.find(param_id) != exclude_ids.end();
  }

  inline rclcpp::Logger get_logger() const
  {
    return rclcpp::get_logger("mavros.param");
  }

private:
  template<typename T, typename R>
  static rclcpp::ParameterValue ext_load(const ExtValue & raw)
  {
    T v;
    std::memcpy(&v, raw.data(), sizeof(v));
    return rclcpp::ParameterValue(static_cast<R>(v));
  }

  template<typename T>
  static void ext_store(ExtValue & raw, T v)
  {
    std::memcpy(raw.data(), &v, sizeof(v));
  }

  //! Store integer, return false if it is out of range of the type
  template<typename T>
  static bool ext_store_int(ExtValue & raw, int64_t v)
  {
    if (v < static_cast<int64_t>(std::numeric_limits<T>::min()) ||
      v > static_cast<int64_t>(std::numeric_limits<T>::max()))
    {
      return false;
    }

    ext_store(raw, static_cast<T>(v));
    return true;
  }

  //! Check that string is a valid UTF-8 without control characters
  static bool is_utf8_text(const std::string & s)
  {
    size_t i = 0;
    while (i < s.size()) {
      const uint8_t c = s[i];
      size_t len;
      uint32_t cp;

      if (c < 0x80) {
        len = 1; cp = c;
      } else if ((c & 0xe0) == 0xc0) {
        len = 2; cp = c & 0x1f;
      } else if ((c & 0xf0) == 0xe0) {
        len = 3; cp = c & 0x0f;
      } else if ((c & 0xf8) == 0xf0) {
        len = 4; cp = c & 0x07;
      } else {
        return false;
      }

      if (i + len > s.size()) {
        return false;
      }
      for (size_t k = 1; k < len; k++) {
        const uint8_t cc = s[i + k];
        if ((cc & 0xc0) != 0x80) {
          return false;
        }
        cp = (cp << 6) | (cc & 0x3f);
      }

      static constexpr uint32_t min_cp[] = {0, 0, 0x80, 0x800, 0x10000};
      if (cp < min_cp[len] || cp > 0x10ffff || (cp >= 0xd800 && cp <= 0xdfff)) {
        return false;   // overlong, out of range or surrogate
      }
      if (cp < 0x20 && cp != '\t' && cp != '\n' && cp != '\r') {
        return false;   // control character: binary data
      }

      i += len;
    }

    return true;
  }
};


/**
 * @brief Parameter set transaction data
 */
class ParamSetOpt
{
public:
  struct Result
  {
    bool success;
    Parameter param;
    std::string reason{};
  };

  ParamSetOpt(const Parameter & _p, size_t _rem)
  : param(_p),
    retries_remaining(_rem)
  {}

  Parameter param;
  std::atomic<size_t> retries_remaining;
  std::atomic<bool> completed{false};
  //! PARAM_EXT_ACK said that the value is received, do not resend
  std::atomic<bool> in_progress{false};
  std::promise<Result> promise;
};


/**
 * @brief Parameter manipulation plugin
 * @plugin param
 *
 * Implements the
 * [MAVLink Parameter Protocol](https://mavlink.io/en/services/parameter.html)
 * and the
 * [Extended Parameter Protocol](https://mavlink.io/en/services/parameter_ext.html).
 *
 * Parameters of both protocols are in one list. The classic list is pulled
 * first, then the extended one. A parameter that the device serves by both
 * protocols is read and written by the classic one. Extended parameters
 * are taken from the target component only.
 *
 * MAVLink has no capability flag for the extended protocol, so the plugin
 * asks for the extended list once per connection, and uses the protocol
 * if the device answers.
 *
 * The [encoding](https://mavlink.io/en/services/parameter.html#parameter-encoding)
 * of the values of the classic protocol comes from the capability flags
 * `PARAM_ENCODE_BYTEWISE` and `PARAM_ENCODE_C_CAST`. For a device that
 * sets none of them, it is C-cast for ArduPilot and byte-wise for others.
 *
 * `PARAM_ERROR` fails a set without waiting for the timeout, and skips
 * an index that the device can not read while the list is pulled.
 *
 * The list is pulled 10 seconds after the connection, `param_auto_pull`
 * switches that off. An autopilot may slow its telemetry down while it
 * streams the list (ArduPilot: by four times), which lasts for tens of
 * seconds on a slow link. A paced pull (`param_pull_interval`) reads the
 * classic parameters one by one instead, at most four requests at a time,
 * and leaves the telemetry at its rate. On a fast link it takes much
 * longer than the list.
 */
class ParamPlugin : public plugin::Plugin
{
public:
  explicit ParamPlugin(plugin::UASPtr uas_)
  : Plugin(uas_, "param", rclcpp::NodeOptions().start_parameter_services(
        false).start_parameter_event_publisher(false)),
    BOOTUP_TIME(10s),
    param_set_timeout(1s),
    param_list_timeout(30s),
    param_retries_count(3),
    param_count(-1),
    param_state(PR::IDLE),
    param_rx_retries(param_retries_count),
    is_timedout(false)
  {
    auto event_qos = rclcpp::ParameterEventsQoS();

#ifdef USE_OLD_RMW_QOS
    auto qos = rclcpp::ParametersQoS().get_rmw_qos_profile();
#else
    auto qos = rclcpp::ParametersQoS();
#endif

    //! Parameter change notifications (new/updated/changed).
    param_event_pub = node->create_publisher<mavros_msgs::msg::ParamEvent>("~/event", event_qos);
    //! Standard ROS parameter events (on /parameter_events).
    std_event_pub = node->create_publisher<rcl_interfaces::msg::ParameterEvent>(
      PSN::events,
      event_qos);

    srv_cg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // Custom parameter services
    //! Fetch all parameters from the device (PARAM_REQUEST_LIST).
    pull_srv =
      node->create_service<mavros_msgs::srv::ParamPull>(
      "~/pull",
      std::bind(&ParamPlugin::pull_cb, this, _1, _2), qos, srv_cg);
    //! Set a single parameter value (PARAM_SET).
    set_srv =
      node->create_service<mavros_msgs::srv::ParamSetV2>(
      "~/set",
      std::bind(&ParamPlugin::set_cb, this, _1, _2), qos, srv_cg);

    // Standard parameter services

    //! Get parameter values from the local cache.
    get_parameters_srv = node->create_service<rcl_interfaces::srv::GetParameters>(
      PSN::get_parameters,
      std::bind(&ParamPlugin::get_parameters_cb, this, _1, _2), qos, srv_cg);
    //! Get parameter types from the local cache.
    get_parameter_types_srv = node->create_service<rcl_interfaces::srv::GetParameterTypes>(
      PSN::get_parameter_types,
      std::bind(&ParamPlugin::get_parameter_types_cb, this, _1, _2), qos, srv_cg);
    //! Set parameter values (PARAM_SET for each).
    set_parameters_srv = node->create_service<rcl_interfaces::srv::SetParameters>(
      PSN::set_parameters,
      std::bind(&ParamPlugin::set_parameters_cb, this, _1, _2), qos, srv_cg);
    //! Unsupported: device-side atomic set, always reports failure.
    set_parameters_atomically_srv =
      node->create_service<rcl_interfaces::srv::SetParametersAtomically>(
      PSN::set_parameters_atomically,
      std::bind(&ParamPlugin::set_parameters_atomically_cb, this, _1, _2), qos, srv_cg);
    //! Describe parameter descriptors from the local cache.
    describe_parameters_srv = node->create_service<rcl_interfaces::srv::DescribeParameters>(
      PSN::describe_parameters,
      std::bind(&ParamPlugin::describe_parameters_cb, this, _1, _2), qos, srv_cg);
    //! List parameter names from the local cache.
    list_parameters_srv = node->create_service<rcl_interfaces::srv::ListParameters>(
      PSN::list_parameters,
      std::bind(&ParamPlugin::list_parameters_cb, this, _1, _2), qos, srv_cg);

    enable_node_watch_parameters();

    //! Timeout for a single PARAM_SET retry (seconds).
    node_declare_and_watch_parameter(
      "param_set_timeout", param_set_timeout.seconds(), [this](const rclcpp::Parameter & p) {
        param_set_timeout = rclcpp::Duration::from_seconds(p.as_double());
        // Recreate the retry timer so the new period takes effect for tests.
        timeout_timer.reset();
        timeout_timer =
        node->create_wall_timer(
          param_set_timeout.to_chrono<std::chrono::nanoseconds>(),
          std::bind(&ParamPlugin::timeout_cb, this));
        timeout_timer->cancel();
      });
    //! The pull fails if no new parameter of the list comes for this time (seconds).
    node_declare_and_watch_parameter(
      "param_list_timeout", param_list_timeout.seconds(), [&](const rclcpp::Parameter & p) {
        param_list_timeout = rclcpp::Duration::from_seconds(p.as_double());
      });
    //! Number of retries before reporting a parameter operation as failed.
    node_declare_and_watch_parameter(
      "param_retries", param_retries_count, [&](const rclcpp::Parameter & p) {
        param_retries_count = p.as_int();
      });

    //! Use the extended parameter protocol (PARAM_EXT_*) if the device answers to it.
    node_declare_and_watch_parameter(
      "param_ext", true, [&](const rclcpp::Parameter & p) {
        lock_guard lock(mutex);
        param_ext_enabled = p.as_bool();
        ext_state = EXT::UNKNOWN;
      });

    //! Pull the parameter list after the connection to the device.
    node_declare_and_watch_parameter(
      "param_auto_pull", true, [&](const rclcpp::Parameter & p) {
        lock_guard lock(mutex);
        param_auto_pull = p.as_bool();
      });
    //! Paced pull: time between the requests of single parameters (seconds),
    //! 0 asks for the whole list at once.
    node_declare_and_watch_parameter(
      "param_pull_interval", 0.0, [&](const rclcpp::Parameter & p) {
        lock_guard lock(mutex);
        param_pull_interval = std::max(p.as_double(), 0.0);
        // the period of a timer can not be changed
        if (pace_timer) {
          pace_timer->cancel();
        }
        pace_timer.reset();
        if (param_pull_interval > 0.0) {
          pace_timer = node->create_wall_timer(
            std::chrono::duration<double>(param_pull_interval),
            std::bind(&ParamPlugin::pace_cb, this));
          pace_timer->cancel();
        }
        // a list that is being received goes on without the pacing
        list_paced = false;
      });

    schedule_timer =
      node->create_wall_timer(BOOTUP_TIME, std::bind(&ParamPlugin::schedule_cb, this));
    schedule_timer->cancel();

    timeout_timer =
      node->create_wall_timer(
      param_set_timeout.to_chrono<std::chrono::nanoseconds>(),
      std::bind(&ParamPlugin::timeout_cb, this));
    timeout_timer->cancel();

    enable_connection_cb();
  }

  Subscriptions get_subscriptions() override
  {
    return {
      make_handler(&ParamPlugin::handle_param_value),
      make_handler(&ParamPlugin::handle_param_ext_value),
      make_handler(&ParamPlugin::handle_param_ext_ack),
      make_handler(&ParamPlugin::handle_param_error),
    };
  }

private:
  using lock_guard = std::lock_guard<std::recursive_mutex>;
  using unique_lock = std::unique_lock<std::recursive_mutex>;

  std::recursive_mutex mutex;

  rclcpp::CallbackGroup::SharedPtr srv_cg;
  rclcpp::Service<mavros_msgs::srv::ParamPull>::SharedPtr pull_srv;
  // rclcpp::Service<mavros_msgs::srv::ParamPush>::SharedPtr push_srv;
  rclcpp::Service<mavros_msgs::srv::ParamSetV2>::SharedPtr set_srv;
  // rclcpp::Service<mavros_msgs::srv::ParamGet>::SharedPtr get_srv;

  // NOTE(vooon): override standard ROS2 parameter services
  rclcpp::Service<rcl_interfaces::srv::GetParameters>::SharedPtr get_parameters_srv;
  rclcpp::Service<rcl_interfaces::srv::GetParameterTypes>::SharedPtr get_parameter_types_srv;
  rclcpp::Service<rcl_interfaces::srv::SetParameters>::SharedPtr set_parameters_srv;
  rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr
    set_parameters_atomically_srv;
  rclcpp::Service<rcl_interfaces::srv::DescribeParameters>::SharedPtr describe_parameters_srv;
  rclcpp::Service<rcl_interfaces::srv::ListParameters>::SharedPtr list_parameters_srv;

  rclcpp::Publisher<mavros_msgs::msg::ParamEvent>::SharedPtr param_event_pub;
  rclcpp::Publisher<rcl_interfaces::msg::ParameterEvent>::SharedPtr std_event_pub;

  rclcpp::TimerBase::SharedPtr schedule_timer;   //!< for startup schedule fetch
  rclcpp::TimerBase::SharedPtr timeout_timer;   //!< for timeout resend
  rclcpp::TimerBase::SharedPtr pace_timer;      //!< for the requests of a paced pull

  const std::chrono::nanoseconds BOOTUP_TIME;
  rclcpp::Duration param_set_timeout;
  rclcpp::Duration param_list_timeout;
  int param_retries_count;

  enum class PR
  {
    IDLE,
    RXLIST,
    RXPARAM,
    RXPARAM_TIMEDOUT,
    TXPARAM
  };

  std::unordered_map<std::string, Parameter> parameters;
  std::list<uint16_t> parameters_missing_idx;
  std::unordered_map<std::string, std::shared_ptr<ParamSetOpt>> set_parameters;
  ssize_t param_count;
  PR param_state;

  //! Is the extended parameter protocol served by the device?
  enum class EXT
  {
    UNKNOWN,        //!< not asked yet
    SUPPORTED,      //!< got an answer
    UNSUPPORTED     //!< no answer to the list request
  };

  bool param_ext_enabled{true};
  EXT ext_state{EXT::UNKNOWN};
  bool list_ext{false};         //!< the list being received is the extended one
  bool list_any_ok{false};      //!< one of the lists of the current pull is received
  size_t list_received{0};      //!< number of indexes received of the current list
  //! counts the steps of a pull, for those who wait for it
  std::atomic<uint64_t> list_progress{0};

  //! Requests of a paced pull that may wait for the answer at the same time
  static constexpr size_t PACED_WINDOW = 4;

  bool param_auto_pull{true};
  double param_pull_interval{0.0};
  bool list_paced{false};       //!< the list is read by single requests
  uint16_t paced_next{0};       //!< next index to request
  size_t paced_outstanding{0};  //!< requests without an answer yet

  size_t param_rx_retries;
  std::atomic<bool> is_timedout;
  std::mutex list_cond_mutex;
  std::condition_variable list_receiving;
  bool list_receiving_active{false};

  /* -*- message handlers -*- */

  void handle_param_value(
    const mavlink::mavlink_message_t * msg [[maybe_unused]],
    mavlink::common::msg::PARAM_VALUE & pmsg,
    plugin::filter::SystemAndOk filter [[maybe_unused]])
  {
    lock_guard lock(mutex);

    auto lg = get_logger();
    auto param_id = mavlink::to_string(pmsg.param_id);

    auto update_parameter = [this, &pmsg](Parameter & p, bool is_new) {
        p.stamp = node->now();
        // the device serves it by the classic protocol too: use that one
        p.extended = false;
        p.ext_type = 0;
        if (use_c_cast_encoding()) {
          p.set_value_apm_quirk(pmsg);
        } else {
          p.set_value(pmsg);
        }

        publish_events(p, is_new);

        // check that ack required
        auto set_it = set_parameters.find(p.param_id);
        if (set_it != set_parameters.end() && !set_it->second->param.extended) {
          // Guard against double-set if timeout already fired
          if (!set_it->second->completed.exchange(true)) {
            set_it->second->promise.set_value({true, p});
          }
        }

        RCLCPP_WARN_STREAM_EXPRESSION(
          get_logger(), ((p.param_index != pmsg.param_index &&
          pmsg.param_index != UINT16_MAX) ||
          p.param_count != pmsg.param_count),
          "PR: Param " << p.to_string() << " different index: " << pmsg.param_index << "/" <<
            pmsg.param_count);
      };

    // search
    auto param_it = parameters.find(param_id);
    if (param_it != parameters.end()) {
      // parameter exists
      auto & p = param_it->second;

      update_parameter(p, false);
      RCLCPP_DEBUG_STREAM(lg, "PR: Update param " << p.to_string());

    } else {
      // insert new element
      auto pp =
        parameters.emplace(param_id, Parameter(param_id, pmsg.param_index, pmsg.param_count));
      auto & p = pp.first->second;

      update_parameter(p, true);
      RCLCPP_DEBUG_STREAM(lg, "PR: New param " << p.to_string());
    }

    if (!list_ext) {
      list_rx_progress(pmsg.param_index, pmsg.param_count);
    }
  }

  void handle_param_ext_value(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::PARAM_EXT_VALUE & pmsg,
    plugin::filter::SystemAndOk filter [[maybe_unused]])
  {
    lock_guard lock(mutex);

    // other components (e.g. cameras) serve their own extended parameters
    if (!param_ext_enabled || !uas->is_my_target(msg->sysid, msg->compid)) {
      return;
    }

    ext_state = EXT::SUPPORTED;
    store_ext_value(
      mavlink::to_string(pmsg.param_id), pmsg.param_type, pmsg.param_value,
      pmsg.param_index, pmsg.param_count);

    if (list_ext) {
      list_rx_progress(pmsg.param_index, pmsg.param_count);
    }
  }

  void handle_param_ext_ack(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::PARAM_EXT_ACK & ack,
    plugin::filter::SystemAndOk filter [[maybe_unused]])
  {
    using mavlink::common::PARAM_ACK;

    lock_guard lock(mutex);

    if (!param_ext_enabled || !uas->is_my_target(msg->sysid, msg->compid)) {
      return;
    }

    ext_state = EXT::SUPPORTED;

    auto lg = get_logger();
    auto param_id = mavlink::to_string(ack.param_id);

    std::shared_ptr<ParamSetOpt> opt;
    auto set_it = set_parameters.find(param_id);
    if (set_it != set_parameters.end() && set_it->second->param.extended) {
      opt = set_it->second;
    }

    if (ack.param_result == enum_value(PARAM_ACK::IN_PROGRESS)) {
      // the final result comes by another ack
      RCLCPP_DEBUG(lg, "PR: Param %s set in progress", param_id.c_str());
      if (opt) {
        opt->in_progress = true;
        if (param_state == PR::TXPARAM) {
          restart_timeout_timer();
        }
      }
      return;
    }

    const bool accepted = ack.param_result == enum_value(PARAM_ACK::ACCEPTED);
    std::string reason;
    if (!accepted) {
      reason =
        ack.param_result == enum_value(PARAM_ACK::VALUE_UNSUPPORTED) ?
        "Device does not support that value" : "Device failed to set the value";
      RCLCPP_WARN(lg, "PR: Param %s set rejected: %s", param_id.c_str(), reason.c_str());
    }

    // The ack carries the new value if it is accepted, and the current one otherwise.
    // A rejected set of an unknown parameter does not make it known.
    const bool is_known = parameters.find(param_id) != parameters.end();
    auto * p = (accepted || is_known) ?
      store_ext_value(param_id, ack.param_type, ack.param_value, UINT16_MAX, 0) : nullptr;

    if (opt && !opt->completed.exchange(true)) {
      opt->promise.set_value({accepted, p ? *p : opt->param, reason});
    }
  }

  void handle_param_error(
    const mavlink::mavlink_message_t * msg [[maybe_unused]],
    mavlink::common::msg::PARAM_ERROR & perr,
    plugin::filter::SystemAndOk filter [[maybe_unused]])
  {
    lock_guard lock(mutex);

    // it answers to the request of one system
    if (!uas->is_addressed_to_us(perr.target_system, perr.target_component)) {
      return;
    }

    auto lg = get_logger();
    auto reason = param_error_str(perr.error);
    const bool is_requested_idx = !list_ext && param_state == PR::RXPARAM_TIMEDOUT &&
      !parameters_missing_idx.empty() && perr.param_index == parameters_missing_idx.front();

    if (param_state == PR::TXPARAM && perr.param_index == -1) {
      auto param_id = mavlink::to_string(perr.param_id);
      auto set_it = set_parameters.find(param_id);
      if (set_it == set_parameters.end() || set_it->second->param.extended) {
        return;
      }

      RCLCPP_WARN(lg, "PR: Param %s set rejected: %s", param_id.c_str(), reason);
      // no reason to send it again
      if (!set_it->second->completed.exchange(true)) {
        set_it->second->promise.set_value({false, set_it->second->param, reason});
      }

    } else if (is_requested_idx) {
      RCLCPP_WARN(lg, "PR: request param #%d rejected: %s", perr.param_index, reason);
      skip_missing_param();
    }
  }

  static const char * param_error_str(uint8_t error)
  {
    using PE = mavlink::common::MAV_PARAM_ERROR;

    switch (error) {
      case enum_value(PE::DOES_NOT_EXIST): return "Parameter does not exist";
      case enum_value(PE::VALUE_OUT_OF_RANGE): return "Value is out of range";
      case enum_value(PE::PERMISSION_DENIED): return "Permission denied";
      case enum_value(PE::COMPONENT_NOT_FOUND): return "Component not found";
      case enum_value(PE::READ_ONLY): return "Parameter is read-only";
      case enum_value(PE::TYPE_UNSUPPORTED): return "Parameter type is not supported";
      case enum_value(PE::TYPE_MISMATCH): return "Parameter type does not match";
      case enum_value(PE::READ_FAIL): return "Reading of the parameter failed";
      default: return "Parameter protocol error";
    }
  }

  /**
   * Encoding of the values in PARAM_VALUE and PARAM_SET.
   *
   * The device says it by a capability flag. One that sets none of them
   * (or both) is known by its type: ArduPilot uses C-cast, others byte-wise.
   */
  bool use_c_cast_encoding()
  {
    const bool c_cast = uas->has_capability(uas::MAV_CAP::PARAM_ENCODE_C_CAST);
    const bool bytewise = uas->has_capability(uas::MAV_CAP::PARAM_ENCODE_BYTEWISE);

    if (c_cast != bytewise) {
      return c_cast;
    }

    return uas->is_ardupilotmega();
  }

  /* -*- common parts of the message handlers -*- */

  void publish_events(const Parameter & p, bool is_new)
  {
    param_event_pub->publish(p.to_event_msg());

    rcl_interfaces::msg::ParameterEvent evt{};
    evt.stamp = p.stamp;
    evt.node = node->get_fully_qualified_name();
    if (is_new) {
      evt.new_parameters.push_back(p.to_parameter_msg());
    } else {
      evt.changed_parameters.push_back(p.to_parameter_msg());
    }

    std_event_pub->publish(evt);
  }

  /**
   * Store the value of an extended parameter.
   *
   * @param index  UINT16_MAX if it is not known, as in PARAM_EXT_ACK
   * @return the parameter, nullptr if the classic protocol serves it
   */
  Parameter * store_ext_value(
    const std::string & param_id, uint8_t type, const Parameter::ExtValue & value,
    uint16_t index, uint16_t count)
  {
    auto lg = get_logger();

    auto param_it = parameters.find(param_id);
    if (param_it != parameters.end() && !param_it->second.extended) {
      RCLCPP_DEBUG(lg, "PR: Extended value of classic param %s ignored", param_id.c_str());
      return nullptr;
    }

    const bool is_new = param_it == parameters.end();
    if (is_new) {
      param_it = parameters.emplace(param_id, Parameter(param_id, index, count)).first;
    }

    auto & p = param_it->second;
    p.stamp = node->now();
    p.set_value_ext(type, value);
    if (index != UINT16_MAX) {
      p.param_index = index;
      p.param_count = count;
    }

    publish_events(p, is_new);
    RCLCPP_DEBUG_STREAM(
      lg, "PR: " << (is_new ? "New" : "Update") << " ext param " << p.to_string());

    return &p;
  }

  /**
   * Account a received value of the list that is being received.
   */
  void list_rx_progress(uint16_t rx_index, uint16_t rx_count)
  {
    auto lg = get_logger();

    if (param_state == PR::RXLIST || param_state == PR::RXPARAM ||
      param_state == PR::RXPARAM_TIMEDOUT)
    {
      // we received first param. setup list timeout
      if (param_state == PR::RXLIST) {
        param_count = rx_count;
        param_state = PR::RXPARAM;

        parameters_missing_idx.clear();
        if (param_count != UINT16_MAX) {
          RCLCPP_DEBUG(lg, "PR: waiting %zu parameters", param_count);
          // declare that all parameters are missing
          for (uint16_t idx = 0; idx < param_count; idx++) {
            parameters_missing_idx.push_back(idx);
          }
        } else {
          RCLCPP_WARN(
            lg, "PR: FCU does not know index for first element! "
            "Param list may be truncated.");
        }

        if (list_paced && param_count != UINT16_MAX && pace_timer) {
          paced_next = 0;
          paced_outstanding = 0;
          pace_timer->reset();
        } else if (list_paced) {
          // nothing to count the requests by
          list_paced = false;
          param_request_list();
        }
      }

      // trying to avoid endless rerequest loop
      // Issue #276
      bool it_is_first_requested = false;
      if (!parameters_missing_idx.empty()) {
        it_is_first_requested = (parameters_missing_idx.front() == rx_index);
      }

      // remove idx for that message
      const auto missing_before = parameters_missing_idx.size();
      parameters_missing_idx.remove(rx_index);
      const bool is_new_idx = missing_before != parameters_missing_idx.size();
      if (is_new_idx) {
        list_received++;
        list_progress++;
      }
      if (is_new_idx && is_pacing()) {
        if (paced_outstanding > 0) {
          paced_outstanding--;
        }
        param_rx_retries = param_retries_count;
      }

      // in receiving mode we use param_rx_retries for LIST and PARAM
      if (it_is_first_requested) {
        RCLCPP_DEBUG(
          lg, "PR: got a value of a requested param idx=%u, "
          "resetting retries count", rx_index);
        param_rx_retries = param_retries_count;
      } else if (param_state == PR::RXPARAM_TIMEDOUT) {
        RCLCPP_INFO(
          lg, "PR: got an unsolicited param value idx=%u, "
          "not resetting retries count %zu", rx_index, param_rx_retries);
      }

      // Unsolicited replies must not postpone the current missing parameter's retry.
      if (param_state != PR::RXPARAM_TIMEDOUT || it_is_first_requested) {
        restart_timeout_timer();
      }

      /* index starting from 0, receivig done */
      if (parameters_missing_idx.empty()) {
        ssize_t missed = list_missed();
        RCLCPP_INFO_EXPRESSION(lg, missed == 0, "PR: %s list received", list_name());
        RCLCPP_WARN_EXPRESSION(
          lg,
          missed > 0, "PR: %s list received, but %zd parametars are missed",
          list_name(), missed);
        finish_list(true);

      } else if (param_state == PR::RXPARAM_TIMEDOUT && it_is_first_requested) {
        uint16_t first_miss_idx = parameters_missing_idx.front();
        RCLCPP_DEBUG(lg, "PR: requesting next timed out parameter idx=%u", first_miss_idx);
        param_request_read("", first_miss_idx);
      }
    }
  }

  /* -*- low-level send function -*- */

  void param_request_list()
  {
    if (list_ext) {
      RCLCPP_DEBUG(get_logger(), "PR:m: request ext list");

      mavlink::common::msg::PARAM_EXT_REQUEST_LIST rql{};
      uas->msg_set_target(rql);

      uas->send_message(rql);
      return;
    }

    if (list_paced) {
      // the first value tells the number of them
      param_request_read("", 0);
      return;
    }

    RCLCPP_DEBUG(get_logger(), "PR:m: request list");

    mavlink::common::msg::PARAM_REQUEST_LIST rql{};
    uas->msg_set_target(rql);

    uas->send_message(rql);
  }

  void param_request_read(const std::string & id, int16_t index = -1)
  {
    rcpputils::require_true(index >= -1);

    RCLCPP_DEBUG(
      get_logger(), "PR:m: request %s'%s', idx %d", list_ext ? "ext " : "", id.c_str(), index);

    if (list_ext) {
      mavlink::common::msg::PARAM_EXT_REQUEST_READ rqr{};
      uas->msg_set_target(rqr);
      rqr.param_index = index;

      if (index == -1) {
        mavlink::set_string(rqr.param_id, id);
      }

      uas->send_message(rqr);
      return;
    }

    mavlink::common::msg::PARAM_REQUEST_READ rqr{};
    uas->msg_set_target(rqr);
    rqr.param_index = index;

    if (index != -1) {
      mavlink::set_string(rqr.param_id, id);
    }

    uas->send_message(rqr);
  }

  void param_set(const Parameter & param)
  {
    RCLCPP_DEBUG_STREAM(get_logger(), "PR:m: set param " << param.to_string());

    if (param.extended) {
      mavlink::common::msg::PARAM_EXT_SET ps{};
      std::string reason;
      // the value is checked before the first send
      if (!param.to_param_ext_set(ps, reason)) {
        return;
      }

      uas->msg_set_target(ps);

      uas->send_message(ps);
      return;
    }

    // GCC 4.8 can't type out lambda return
    auto ps = ([this, &param]() -> mavlink::common::msg::PARAM_SET {
        if (use_c_cast_encoding()) {
          return param.to_param_set_apm_qurk();
        } else {
          return param.to_param_set();
        }
      })();

    uas->msg_set_target(ps);

    uas->send_message(ps);
  }

  /* -*- mid-level functions -*- */

  void clear_all_parameters()
  {
    rcl_interfaces::msg::ParameterEvent evt{};
    evt.stamp = node->now();
    evt.node = node->get_fully_qualified_name();

    for (const auto & p : parameters) {
      evt.deleted_parameters.push_back(p.second.to_parameter_msg());
    }

    parameters.clear();
    std_event_pub->publish(evt);
  }

  void connection_cb(bool connected) override
  {
    lock_guard lock(mutex);

    if (connected) {
      // another device may be there
      ext_state = EXT::UNKNOWN;
      if (param_auto_pull) {
        schedule_pull();
      }
    } else {
      schedule_timer->cancel();
      if (param_state != PR::IDLE) {
        is_timedout = true;
        list_ext = false;
        go_idle();
        notify_list_receiving();
      }
      clear_all_parameters();
    }
  }

  void schedule_pull()
  {
    schedule_timer->reset();
  }

  void schedule_cb()
  {
    lock_guard lock(mutex);
    schedule_timer->cancel();

    if (param_state != PR::IDLE) {
      // try later
      RCLCPP_DEBUG(get_logger(), "PR: busy, reschedule pull");
      schedule_pull();
      return;
    }

    RCLCPP_DEBUG(get_logger(), "PR: start scheduled pull");
    start_pull();
  }

  //! Start to receive the lists: the classic one, then the extended one
  void start_pull()
  {
    begin_list_receiving();
    clear_all_parameters();
    list_any_ok = false;

    start_list(false);
  }

  void start_list(bool ext)
  {
    list_ext = ext;
    // extended parameters are few, their list is not paced
    list_paced = !ext && pace_timer != nullptr;
    list_received = 0;
    list_progress++;
    parameters_missing_idx.clear();
    param_state = PR::RXLIST;
    param_rx_retries = param_retries_count;

    restart_timeout_timer();
    param_request_list();
  }

  /**
   * The list is received, or there is nothing more to wait for.
   *
   * @param ok  the device answered to the list request
   */
  void finish_list(bool ok)
  {
    list_any_ok = list_any_ok || ok;

    if (!list_ext && param_ext_enabled && ext_state != EXT::UNSUPPORTED) {
      start_list(true);
      return;
    }

    list_ext = false;
    is_timedout = !list_any_ok;
    go_idle();
    notify_list_receiving();
  }

  const char * list_name() const
  {
    return list_ext ? "extended parameters" : "parameters";
  }

  ssize_t list_missed() const
  {
    return param_count - static_cast<ssize_t>(list_received);
  }

  void timeout_cb()
  {
    lock_guard lock(mutex);
    timeout_timer->cancel();

    auto lg = get_logger();

    if (param_state == PR::RXLIST && param_rx_retries > 0) {
      param_rx_retries--;
      if (list_ext) {
        // most devices do not serve the extended protocol
        RCLCPP_DEBUG(lg, "PR: request ext list timeout, retries left %zu", param_rx_retries);
      } else {
        RCLCPP_WARN(lg, "PR: request list timeout, retries left %zu", param_rx_retries);
      }

      restart_timeout_timer();
      param_request_list();

    } else if (param_state == PR::RXLIST && list_ext) {
      RCLCPP_INFO(lg, "PR: no answer to PARAM_EXT request, extended parameters are not used");
      ext_state = EXT::UNSUPPORTED;
      finish_list(false);

    } else if (param_state == PR::RXLIST) {
      RCLCPP_ERROR(lg, "PR: request list timeout, no retries left");
      finish_list(false);

    } else if (param_state == PR::RXPARAM || param_state == PR::RXPARAM_TIMEDOUT) {
      if (parameters_missing_idx.empty()) {
        RCLCPP_WARN(
          lg, "PR: missing list is clear, but we in RXPARAM state, "
          "maybe last rerequest fails. Params missed: %zd",
          list_missed());
        finish_list(true);
        return;
      }

      if (is_pacing() && param_rx_retries > 0) {
        // answers are lost: their indexes are requested again after the last one
        param_rx_retries--;
        RCLCPP_WARN(
          lg, "PR: no answer to %zu paced requests, retries left %zu",
          paced_outstanding, param_rx_retries);
        paced_outstanding = 0;
        restart_timeout_timer();
        return;
      }

      // what is still missing is requested one by one, each after the answer to the previous
      stop_pacing();

      param_state = PR::RXPARAM_TIMEDOUT;
      uint16_t first_miss_idx = parameters_missing_idx.front();
      if (param_rx_retries > 0) {
        param_rx_retries--;
        RCLCPP_WARN(
          lg, "PR: request param #%u timeout, retries left %zu, and %zu params still missing",
          first_miss_idx, param_rx_retries, parameters_missing_idx.size());
        restart_timeout_timer();
        param_request_read("", first_miss_idx);

      } else {
        RCLCPP_ERROR(lg, "PR: request param #%u completely missing.", first_miss_idx);
        skip_missing_param();
      }

    } else if (param_state == PR::TXPARAM) {
      auto it = set_parameters.begin();
      if (it == set_parameters.end()) {
        RCLCPP_DEBUG(lg, "PR: send list empty, but state TXPARAM");
        go_idle();
        return;
      }

      if (it->second->retries_remaining > 0 && it->second->in_progress) {
        // the device has the value, wait for the final ack
        it->second->retries_remaining--;
        restart_timeout_timer();

      } else if (it->second->retries_remaining > 0) {
        it->second->retries_remaining--;
        RCLCPP_WARN(
          lg, "PR: Resend param set for %s, retries left %zu",
          it->second->param.param_id.c_str(),
          it->second->retries_remaining.load());
        restart_timeout_timer();
        param_set(it->second->param);

      } else {
        RCLCPP_ERROR(
          lg, "PR: Param set for %s timed out.",
          it->second->param.param_id.c_str());
        // Guard against double-set if param value arrives late
        if (!it->second->completed.exchange(true)) {
          it->second->promise.set_value({false, it->second->param, "Timed out"});
        }
      }

    } else {
      RCLCPP_DEBUG(lg, "PR: timeout in IDLE!");
    }
  }

  //! Give up the first missing index of the list, go to the next one
  void skip_missing_param()
  {
    auto lg = get_logger();

    parameters_missing_idx.pop_front();
    if (!parameters_missing_idx.empty()) {
      restart_timeout_timer();
      param_rx_retries = param_retries_count;
      uint16_t first_miss_idx = parameters_missing_idx.front();

      RCLCPP_WARN(
        lg, "PR: %zu params still missing, trying to request next: #%u",
        parameters_missing_idx.size(), first_miss_idx);
      param_request_read("", first_miss_idx);
    } else {
      ssize_t missed = list_missed();
      RCLCPP_WARN(
        lg, "PR: %s list received, but %zd parameters are missed",
        list_name(), missed);
      finish_list(true);
    }
  }

  //! Requests of the paced pull are still being sent
  bool is_pacing() const
  {
    return list_paced && param_state == PR::RXPARAM && paced_next < param_count;
  }

  void stop_pacing()
  {
    list_paced = false;
    if (pace_timer) {
      pace_timer->cancel();
    }
  }

  //! Paced pull: request the next index of the list
  void pace_cb()
  {
    lock_guard lock(mutex);

    // an index may have come unrequested
    auto & missing = parameters_missing_idx;
    while (is_pacing() && std::find(missing.begin(), missing.end(), paced_next) == missing.end()) {
      paced_next++;
    }

    if (!is_pacing()) {
      // all are requested: the timeout looks after those that did not come
      if (pace_timer) {
        pace_timer->cancel();
      }
      return;
    }

    if (paced_outstanding < PACED_WINDOW) {
      paced_outstanding++;
      param_request_read("", paced_next++);
    }
  }

  void restart_timeout_timer()
  {
    is_timedout = false;
    timeout_timer->reset();
  }

  void go_idle()
  {
    param_state = PR::IDLE;
    timeout_timer->cancel();
    stop_pacing();
  }

  void begin_list_receiving()
  {
    std::lock_guard<std::mutex> cond_lock(list_cond_mutex);
    list_receiving_active = true;
  }

  void notify_list_receiving()
  {
    {
      std::lock_guard<std::mutex> cond_lock(list_cond_mutex);
      list_receiving_active = false;
    }
    list_receiving.notify_all();
  }

  bool wait_fetch_all()
  {
    std::unique_lock<std::mutex> lock(list_cond_mutex);

    // a long list on a slow link takes minutes: wait for as long as it goes on
    for (;; ) {
      const uint64_t progress = list_progress;
      const bool done = list_receiving.wait_for(
        lock,
        param_list_timeout.to_chrono<std::chrono::nanoseconds>(),
        [this]() {return !list_receiving_active;});

      if (done) {
        return !is_timedout;
      }
      if (progress == list_progress) {
        return false;
      }
    }
  }

  ParamSetOpt::Result wait_param_set_ack_for(const std::shared_ptr<ParamSetOpt> opt)
  {
    auto future = opt->promise.get_future();

    auto wres = future.wait_for(param_set_timeout.to_chrono<std::chrono::nanoseconds>() *
        (param_retries_count + 2));
    if (wres != std::future_status::ready) {
      return {false, opt->param, "Timed out"};
    }

    return future.get();
  }

  /**
   * Choose the protocol for the new value of the parameter, and check the value.
   *
   * @return empty string, or the reason why the value can not be sent
   */
  std::string prepare_param_set(Parameter & param)
  {
    unique_lock lock(mutex);

    // a parameter not known yet goes by the protocol that can carry the value
    if (!param.extended && param_index_unknown(param) &&
      Parameter::needs_extended(param.param_value))
    {
      param.extended = true;
      param.ext_type = 0;
    }

    if (param.extended) {
      if (!param_ext_enabled) {
        return "Value needs the extended parameter protocol, which is disabled";
      }

      mavlink::common::msg::PARAM_EXT_SET ps{};
      std::string reason;
      if (!param.to_param_ext_set(ps, reason)) {
        return reason;
      }
    } else if (!Parameter::is_classic_type(param.param_value)) {
      return utils::format(
        "%s value can not be sent by the parameter protocol",
        rclcpp::to_string(param.param_value.get_type()).c_str());
    }

    return "";
  }

  //! true if the device did not report that parameter
  bool param_index_unknown(const Parameter & param)
  {
    return parameters.find(param.param_id) == parameters.end();
  }

  ParamSetOpt::Result send_param_set_and_wait(Parameter param)
  {
    auto reason = prepare_param_set(param);
    if (!reason.empty()) {
      RCLCPP_ERROR(
        get_logger(), "PR: Param %s set failed: %s", param.param_id.c_str(), reason.c_str());
      return {false, param, reason};
    }

    unique_lock lock(mutex);

    // add to waiting list
    auto opt = std::make_shared<ParamSetOpt>(param, param_retries_count);
    set_parameters[param.param_id] = opt;

    param_state = PR::TXPARAM;
    restart_timeout_timer();
    param_set(param);

    lock.unlock();
    auto res = wait_param_set_ack_for(opt);
    lock.lock();

    // free opt data
    set_parameters.erase(param.param_id);

    go_idle();
    return res;
  }

  //! Find and copy parameter
  //  Would return new empty instance for unknown id's
  Parameter copy_parameter(const std::string & param_id)
  {
    unique_lock lock(mutex);

    auto it = parameters.find(param_id);
    if (it == parameters.end()) {
      return Parameter(param_id);
    }

    return it->second;
  }

  /* -*- ROS callbacks -*- */

  /**
   * @brief fetches all parameters from device
   * @service ~param/pull
   */
  void pull_cb(
    const mavros_msgs::srv::ParamPull::Request::SharedPtr req,
    mavros_msgs::srv::ParamPull::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    auto is_in_progress = [&]() -> bool {
        return
          param_state == PR::RXLIST ||
          param_state == PR::RXPARAM ||
          param_state == PR::RXPARAM_TIMEDOUT
        ;
      };

    if ((param_state == PR::IDLE && parameters.empty()) ||
      req->force_pull)
    {
      if (!req->force_pull) {
        RCLCPP_DEBUG(get_logger(), "PR: start pull");
      } else {
        RCLCPP_INFO(get_logger(), "PR: start force pull");
      }

      schedule_timer->cancel();
      start_pull();

      lock.unlock();
      res->success = wait_fetch_all();

    } else if (is_in_progress()) {
      lock.unlock();
      res->success = wait_fetch_all();

    } else {
      lock.unlock();
      res->success = true;
    }

    lock.lock();
    res->param_received = parameters.size();
  }

  /**
   * @brief sets parameter value
   * @service ~param/set
   */
  void set_cb(
    const mavros_msgs::srv::ParamSetV2::Request::SharedPtr req,
    mavros_msgs::srv::ParamSetV2::Response::SharedPtr res)
  {
    {
      unique_lock lock(mutex);

      if (param_state == PR::RXLIST || param_state == PR::RXPARAM ||
        param_state == PR::RXPARAM_TIMEDOUT)
      {
        RCLCPP_ERROR(get_logger(), "PR: receiving not complete");
        // throw std::runtime_error("receiving in progress");
        res->success = false;
        return;
      }
      lock.unlock();
    }

    if (Parameter::check_exclude_param_id(req->param_id) && !req->force_set) {
      RCLCPP_INFO_STREAM(get_logger(), "PR: parameter set excluded: " << req->param_id);
      res->success = false;
      return;
    }

    auto to_send = copy_parameter(req->param_id);
    if (to_send.param_value.get_type() == rclcpp::PARAMETER_NOT_SET && !req->force_set) {
      RCLCPP_ERROR_STREAM(get_logger(), "PR: Unknown parameter to set: " << req->param_id);
      res->success = false;
      return;
    }

    to_send.set_requested_value(rclcpp::ParameterValue(req->value));
    auto sres = send_param_set_and_wait(to_send);
    res->success = sres.success;
    res->value = sres.param.param_value.to_value_msg();
  }

  /**
   * @brief Get parameters (std)
   */
  void get_parameters_cb(
    const rcl_interfaces::srv::GetParameters::Request::SharedPtr req,
    rcl_interfaces::srv::GetParameters::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    for (auto name : req->names) {
      auto it = parameters.find(name);
      if (it == parameters.end()) {
        RCLCPP_WARN_STREAM(get_logger(), "PR: Failed to get parameter type: " << name);
        // return PARAMETER_NOT_SET
        res->values.emplace_back();
        continue;
      }

      res->values.push_back(it->second.param_value.to_value_msg());
    }
  }

  /**
   * @brief Get parameter types (std)
   */
  void get_parameter_types_cb(
    const rcl_interfaces::srv::GetParameterTypes::Request::SharedPtr req,
    rcl_interfaces::srv::GetParameterTypes::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    for (auto name : req->names) {
      auto it = parameters.find(name);
      if (it == parameters.end()) {
        RCLCPP_WARN_STREAM(get_logger(), "PR: Failed to get parameter type: " << name);
        res->types.emplace_back(rclcpp::PARAMETER_NOT_SET);
        continue;
      }

      res->types.emplace_back(it->second.param_value.get_type());
    }
  }

  /**
   * @brief Set parameters (std)
   */
  void set_parameters_cb(
    const rcl_interfaces::srv::SetParameters::Request::SharedPtr req,
    rcl_interfaces::srv::SetParameters::Response::SharedPtr res)
  {
    for (const auto & p : req->parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      if (Parameter::check_exclude_param_id(p.name)) {
        RCLCPP_WARN_STREAM(get_logger(), "PR: parameter set excluded: " << p.name);

        result.successful = false;
        result.reason = "Parameter excluded. "
          "Use ~/set with force if you really need to send that value";
        res->results.push_back(result);
        continue;
      }

      auto to_send = copy_parameter(p.name);
      if (to_send.param_value.get_type() == rclcpp::PARAMETER_NOT_SET) {
        RCLCPP_ERROR_STREAM(get_logger(), "PR: Unknown parameter to set: " << p.name);

        result.successful = false;
        result.reason = "Undeclared parameter";
        res->results.push_back(result);
        continue;
      }

      to_send.set_requested_value(rclcpp::ParameterValue(p.value));

      // NOTE(vooon): It is possible to fill-in send list at once.
      //              But then it's hard to wait for each result.
      auto sres = send_param_set_and_wait(to_send);
      result.successful = sres.success;
      result.reason = sres.reason;
      res->results.push_back(result);
    }
  }

  /**
   * @brief Get parameters atomically (std)
   */
  void set_parameters_atomically_cb(
    const rcl_interfaces::srv::SetParametersAtomically::Request::SharedPtr req [[maybe_unused]],
    rcl_interfaces::srv::SetParametersAtomically::Response::SharedPtr res)
  {
    RCLCPP_ERROR(get_logger(), "PR: Client calls unsupported ~/set_parameters_atomically");
    res->result.successful = false;
    res->result.reason = "device do not support atomic set";
  }

  /**
   * @brief Describe parameters (std)
   */
  void describe_parameters_cb(
    const rcl_interfaces::srv::DescribeParameters::Request::SharedPtr req,
    rcl_interfaces::srv::DescribeParameters::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    for (auto name : req->names) {
      auto it = parameters.find(name);
      if (it == parameters.end()) {
        RCLCPP_WARN_STREAM(
          get_logger(), "PR: Failed to describe parameters: " << name);
        res->descriptors.emplace_back();
        continue;
      }

      res->descriptors.push_back(it->second.to_descriptor());
    }
  }

  /**
   * @brief List parameters (std)
   */
  void list_parameters_cb(
    const rcl_interfaces::srv::ListParameters::Request::SharedPtr req [[maybe_unused]],
    rcl_interfaces::srv::ListParameters::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    // NOTE(vooon): all fcu parameters are "flat", so no need to check req prefixes or depth
    for (auto p : parameters) {
      res->result.names.emplace_back(p.first);
    }
  }
};

}       // namespace std_plugins
}       // namespace mavros

#include <mavros/mavros_plugin_register_macro.hpp>  // NOLINT
MAVROS_PLUGIN_REGISTER(mavros::std_plugins::ParamPlugin)
