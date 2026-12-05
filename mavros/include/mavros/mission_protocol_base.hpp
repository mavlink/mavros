/*
 * Copyright 2014,2015,2016,2017,2018,2021 Vladimir Ermakov.
 * Copyright 2021 Charlie Burge.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief Mission base plugin
 * @file mission_protocol_base.h
 * @author Vladimir Ermakov <vooon341@gmail.com>
 * @author Charlie Burge <charlieburge@yahoo.com>
 *
 * @addtogroup plugin
 * @{
 */

#pragma once

#ifndef MAVROS__MISSION_PROTOCOL_BASE_HPP_
#define MAVROS__MISSION_PROTOCOL_BASE_HPP_

#include <algorithm>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <string>
#include <vector>
#include <condition_variable>

#include "rcpputils/asserts.hpp"
#include "mavros/mavros_uas.hpp"
#include "mavros/plugin.hpp"
#include "mavros/plugin_filter.hpp"
#include "mavros/qos.hpp"

#include "mavros_msgs/msg/waypoint_list.hpp"
#include "mavros_msgs/srv/waypoint_clear.hpp"
#include "mavros_msgs/srv/waypoint_pull.hpp"
#include "mavros_msgs/srv/waypoint_push.hpp"

namespace mavros
{
namespace plugin
{
using namespace std::placeholders;          // NOLINT
using namespace std::chrono_literals;       // NOLINT

using utils::enum_value;
using mavlink::common::MAV_CMD;
using mavlink::common::MAV_FRAME;
using mavlink::standard::MAV_PROTOCOL_CAPABILITY;
using mavlink::common::msg::MISSION_ITEM;
using mavlink::common::msg::MISSION_ITEM_INT;
using MRES = mavlink::common::MAV_MISSION_RESULT;
using MTYPE = mavlink::common::MAV_MISSION_TYPE;
using MFilter = plugin::filter::SystemAndOk;

/**
 * @brief Passes what SystemAndOk passes, if the message is addressed to us or broadcast.
 *
 * The FCU addresses its side of a transfer to whoever started it. Another
 * client's transfer (e.g. a GCS sharing the FCU link) is routed to us as well,
 * and its items, requests and acks must not drive ours.
 */
class AddressedToUsAndOk : public plugin::filter::SystemAndOk
{
public:
  //! Target ids of a raw message are ours or broadcast (0).
  static bool targets_us(plugin::UASPtr uas, const mavlink::mavlink_message_t * cmsg)
  {
    // Look the message up in the common dialect table directly: every message
    // this plugin handles is in it, and mavconn's mavlink_get_msg_entry() only
    // works once a MAVConn link has initialised its table, which a UAS running
    // without a router in the same process never does.
    const auto & entries = mavlink::common::MESSAGE_ENTRIES;
    const auto entry = std::lower_bound(
      entries.begin(), entries.end(), cmsg->msgid,
      [](const mavlink::mavlink_msg_entry_t & e, uint32_t id) {return e.msgid < id;});
    if (entry == entries.end() || entry->msgid != cmsg->msgid) {
      return false;  // unknown here: not a message this filter is meant for
    }

    uint8_t tgt_system = 0, tgt_component = 0;
    if ((entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_SYSTEM) &&
      entry->target_system_ofs < cmsg->len)
    {
      tgt_system = _MAV_PAYLOAD(cmsg)[entry->target_system_ofs];
    }
    if ((entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_COMPONENT) &&
      entry->target_component_ofs < cmsg->len)
    {
      tgt_component = _MAV_PAYLOAD(cmsg)[entry->target_component_ofs];
    }

    return uas->is_addressed_to_us(tgt_system, tgt_component);
  }

  inline bool operator()(
    plugin::UASPtr uas, const mavlink::mavlink_message_t * cmsg,
    const mavconn::Framing framing) override
  {
    return SystemAndOk::operator()(uas, cmsg, framing) && targets_us(uas, cmsg);
  }
};

//! Filter for the transfer handlers: only the FCU's side of our own transfer.
using MTargetedFilter = AddressedToUsAndOk;

// [[[cog:
//
// from pymavlink.dialects.v20 import common
// e = common.enums['MAV_FRAME']
// all_names = [ee.name[len('MAV_FRAME_'):] for ee in e.values()]
// all_names.pop() # remove ENUM_END
// global_names = [v for v in all_names if v.startswith('GLOBAL')]
// local_names = [v for v in all_names if v.startswith(('LOCAL', 'BODY', 'MOCAP',
//     'VISION', 'ESTIM'))]
// other_names = ['MISSION']
//
// waypoint_item_msg = [(v, v) if isinstance(v, str) else v for v in (
//     'frame',
//     'command',
//     ('is_current', 'current'),
//     'autocontinue',
//     'param1',
//     'param2',
//     'param3',
//     'param4',
// )]
// waypoint_coords = [
//     ('x_lat', 'x'),
//     ('y_long', 'y'),
//     ('z_alt', 'z'),
// ]
// mission_item_msg = [
//     ('seq', 'seq'),
//     ('mission_type', 'mission_type'),
// ]
// ]]]
// [[[end]]] (sum: 1B2M2Y8Asg)

//! Thin wrapper for Waypoint message
class MissionItem : public mavros_msgs::msg::Waypoint
{
public:
  uint16_t seq;             //!< sequence number, not a part of ros message
  uint8_t mission_type;     //!< MAV_MISSION_TYPE

  static constexpr double encode_factor(const uint8_t frame)
  {
    switch (frame) {
      // [[[cog:
      // for names, factor in [(global_names, 10000000), (local_names, 10000), (other_names, 1)]:
      //      for name in names:
      //              cog.outl(f"case enum_value(MAV_FRAME::{name}):")
      //      cog.outl(f"  return {factor:1.1f};")
      //
      // cog.outl("default:\n  return 1.0;")
      // ]]]
      case enum_value(MAV_FRAME::GLOBAL):
      case enum_value(MAV_FRAME::GLOBAL_RELATIVE_ALT):
      case enum_value(MAV_FRAME::GLOBAL_INT):
      case enum_value(MAV_FRAME::GLOBAL_RELATIVE_ALT_INT):
      case enum_value(MAV_FRAME::GLOBAL_TERRAIN_ALT):
      case enum_value(MAV_FRAME::GLOBAL_TERRAIN_ALT_INT):
        return 10000000.0;
      case enum_value(MAV_FRAME::LOCAL_NED):
      case enum_value(MAV_FRAME::LOCAL_ENU):
      case enum_value(MAV_FRAME::LOCAL_OFFSET_NED):
      case enum_value(MAV_FRAME::BODY_NED):
      case enum_value(MAV_FRAME::BODY_OFFSET_NED):
      case enum_value(MAV_FRAME::BODY_FRD):
      case enum_value(MAV_FRAME::LOCAL_FRD):
      case enum_value(MAV_FRAME::LOCAL_FLU):
        return 10000.0;
      case enum_value(MAV_FRAME::MISSION):
        return 1.0;
      default:
        return 1.0;
        // [[[end]]] (sum: YuQR6ayuVD)
    }
  }

  explicit MissionItem(const MISSION_ITEM & wpi)
  : mavros_msgs::msg::Waypoint()
  {
    // [[[cog:
    // fields = mission_item_msg + waypoint_item_msg + waypoint_coords
    // for i, (a, b) in enumerate(fields):
    //     cog.outl(f"{a} = wpi.{b};")
    // ]]]
    seq = wpi.seq;
    mission_type = wpi.mission_type;
    frame = wpi.frame;
    command = wpi.command;
    is_current = wpi.current;
    autocontinue = wpi.autocontinue;
    param1 = wpi.param1;
    param2 = wpi.param2;
    param3 = wpi.param3;
    param4 = wpi.param4;
    x_lat = wpi.x;
    y_long = wpi.y;
    z_alt = wpi.z;
    // [[[end]]] (sum: ZKXU97NCjo)
  }

  explicit MissionItem(const MISSION_ITEM_INT & wpi)
  : mavros_msgs::msg::Waypoint()
  {
    // [[[cog:
    // fields = mission_item_msg + waypoint_item_msg + waypoint_coords
    // for i, (a, b) in enumerate(fields):
    //     if a.startswith(('x', 'y')):
    //         cog.outl(f"{a} = wpi.{b} / encode_factor(wpi.frame);")
    //     else:
    //         cog.outl(f"{a} = wpi.{b};")
    // ]]]
    seq = wpi.seq;
    mission_type = wpi.mission_type;
    frame = wpi.frame;
    command = wpi.command;
    is_current = wpi.current;
    autocontinue = wpi.autocontinue;
    param1 = wpi.param1;
    param2 = wpi.param2;
    param3 = wpi.param3;
    param4 = wpi.param4;
    x_lat = wpi.x / encode_factor(wpi.frame);
    y_long = wpi.y / encode_factor(wpi.frame);
    z_alt = wpi.z;
    // [[[end]]] (sum: LgHAKOzeAj)
  }

  explicit MissionItem(const mavros_msgs::msg::Waypoint & other)
  {
    *this = other;
  }

  MissionItem & operator=(const mavros_msgs::msg::Waypoint & other)
  {
    // [[[cog:
    // fields = waypoint_item_msg + waypoint_coords
    // for a, b in fields:
    //     cog.outl(f"{a} = other.{a};")
    // ]]]
    frame = other.frame;
    command = other.command;
    is_current = other.is_current;
    autocontinue = other.autocontinue;
    param1 = other.param1;
    param2 = other.param2;
    param3 = other.param3;
    param4 = other.param4;
    x_lat = other.x_lat;
    y_long = other.y_long;
    z_alt = other.z_alt;
    // [[[end]]] (sum: aHm4Kdbm4e)

    return *this;
  }

  void to_msg(MISSION_ITEM & out) const
  {
    // [[[cog:
    // fields = mission_item_msg + waypoint_item_msg + waypoint_coords
    // for a, b in fields:
    //     cog.outl(f"out.{b} = {a};")
    // ]]]
    out.seq = seq;
    out.mission_type = mission_type;
    out.frame = frame;
    out.command = command;
    out.current = is_current;
    out.autocontinue = autocontinue;
    out.param1 = param1;
    out.param2 = param2;
    out.param3 = param3;
    out.param4 = param4;
    out.x = x_lat;
    out.y = y_long;
    out.z = z_alt;
    // [[[end]]] (sum: eZ7RyXrwIi)
  }

  void to_msg(MISSION_ITEM_INT & out) const
  {
    // [[[cog:
    // fields = mission_item_msg + waypoint_item_msg + waypoint_coords
    // for a, b in fields:
    //     if b.startswith(('x', 'y')):
    //         cog.outl(f"out.{b} = int32_t({a} * encode_factor(frame));")
    //     else:
    //         cog.outl(f"out.{b} = {a};")
    // ]]]
    out.seq = seq;
    out.mission_type = mission_type;
    out.frame = frame;
    out.command = command;
    out.current = is_current;
    out.autocontinue = autocontinue;
    out.param1 = param1;
    out.param2 = param2;
    out.param3 = param3;
    out.param4 = param4;
    out.x = int32_t(x_lat * encode_factor(frame));
    out.y = int32_t(y_long * encode_factor(frame));
    out.z = z_alt;
    // [[[end]]] (sum: t57kFaCXRn)
  }

  friend std::ostream & operator<<(std::ostream & os, const MissionItem & mi);
};

std::ostream & operator<<(std::ostream & os, const MissionItem & mi);


/**
 * @brief Mission protocol base plugin
 */
class MissionBase : public plugin::Plugin
{
public:
  MissionBase(
    plugin::UASPtr uas_, const std::string & name_, MTYPE mission_type_ = MTYPE::MISSION,
    const char * log_prefix_ = "WP",
    const std::chrono::nanoseconds bootup_time_ = 15s)
  : Plugin(uas_, name_),
    mission_type(mission_type_),
    log_prefix(log_prefix_),
    wp_state(WP::IDLE),
    wp_count(0),
    wp_start_id(0),
    wp_end_id(0),
    wp_cur_id(0),
    wp_cur_active(0),
    wp_set_active(0),
    wp_retries(0),
    is_timedout(false),
    reschedule_pull(false),
    do_pull_after_gcs(false),
    enable_partial_push(false),
    use_mission_item_int(false),
    mission_item_int_support_confirmed(false),
    BOOTUP_TIME(bootup_time_),
    mission_list_timeout(30s),
    mission_wp_timeout(1s),
    mission_reschedule_time(5s),
    mission_retries_count(3),
    pull_period(0, 0),
    waypoints_id(0),
    recv_waypoints_id(0),
    fcu_plan_id(0)
  {
    enable_node_watch_parameters();

    //! Timeout for a single mission item transfer/retry (seconds).
    node_declare_and_watch_parameter(
      "mission_wp_timeout", mission_wp_timeout.seconds(), [this](const rclcpp::Parameter & p) {
        mission_wp_timeout = rclcpp::Duration::from_seconds(p.as_double());
        // Recreate the retry timer so the new period takes effect for tests.
        timeout_timer.reset();
        timeout_timer =
        node->create_wall_timer(
          mission_wp_timeout.to_chrono<std::chrono::nanoseconds>(),
          std::bind(&MissionBase::timeout_cb, this));
        timeout_timer->cancel();
      });
    //! Timeout waiting for the whole mission pull/push to finish (seconds).
    node_declare_and_watch_parameter(
      "mission_list_timeout", mission_list_timeout.seconds(), [&](const rclcpp::Parameter & p) {
        mission_list_timeout = rclcpp::Duration::from_seconds(p.as_double());
      });
    //! Number of retries before reporting a mission transfer as failed.
    node_declare_and_watch_parameter(
      "mission_retries", mission_retries_count, [&](const rclcpp::Parameter & p) {
        mission_retries_count = p.as_int();
      });
    //! Delay before re-scheduling a pull when the mission is busy (seconds).
    node_declare_and_watch_parameter(
      "mission_reschedule_time", mission_reschedule_time.seconds(),
      [&](const rclcpp::Parameter & p) {
        mission_reschedule_time = rclcpp::Duration::from_seconds(p.as_double());
      });
    //! Pull again once the last complete list is this old (seconds, 0 disables).
    node_declare_and_watch_parameter(
      "pull_period", pull_period.seconds(), [&](const rclcpp::Parameter & p) {
        lock_guard lock(mutex);
        pull_period = rclcpp::Duration::from_seconds(p.as_double());
        if (pull_period_timer) {
          pull_period_timer->cancel();
          pull_period_timer.reset();
        }
        if (pull_period > rclcpp::Duration(0, 0)) {
          pull_period_timer = node->create_wall_timer(
            pull_period.to_chrono<std::chrono::nanoseconds>(),
            std::bind(&MissionBase::periodic_pull_cb, this));
        }
      });

    wp_retries = mission_retries_count;

    srv_cg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timeout_timer =
      node->create_wall_timer(
      mission_wp_timeout.to_chrono<std::chrono::nanoseconds>(),
      std::bind(&MissionBase::timeout_cb, this));
    timeout_timer->cancel();
  }

  Subscriptions get_subscriptions() override
  {
    Subscriptions ret{
      make_handler(&MissionBase::handle_mission_item),
      make_handler(&MissionBase::handle_mission_item_int),
      make_handler(&MissionBase::handle_mission_request),
      make_handler(&MissionBase::handle_mission_request_int),
      make_handler(&MissionBase::handle_mission_count),
      make_handler(&MissionBase::handle_mission_ack),
    };

    // NOTE(vooon): those messages do not have mission_type and only needed for waypoint plugin
    if (mission_type == MTYPE::MISSION) {
      ret.push_back(make_handler(&MissionBase::handle_mission_current));
      ret.push_back(make_handler(&MissionBase::handle_mission_item_reached));
    }

    return ret;
  }

protected:
  using unique_lock = std::unique_lock<std::recursive_mutex>;
  using lock_guard = std::lock_guard<std::recursive_mutex>;

  std::recursive_mutex mutex;
  //! last complete list: a pull replaces it only when it finishes
  std::vector<MissionItem> waypoints;
  //! items of the pull in progress
  std::vector<MissionItem> recv_waypoints;
  std::vector<MissionItem> send_waypoints;

  const MTYPE mission_type;
  const char * log_prefix;

  enum class WP
  {
    IDLE,
    RXLIST,
    RXWP,
    RXWPINT,
    TXLIST,
    TXPARTIAL,
    TXWP,
    TXWPINT,
    CLEAR,
    SET_CUR
  };

  WP wp_state;
  size_t wp_count;
  size_t wp_start_id;
  size_t wp_end_id;
  size_t wp_cur_id;
  size_t wp_cur_active;
  size_t wp_set_active;
  size_t wp_retries;

  std::atomic<bool> is_timedout;
  std::mutex recv_cond_mutex;
  std::mutex send_cond_mutex;
  std::condition_variable list_receiving;
  std::condition_variable list_sending;
  bool recv_active{false};
  bool send_active{false};

  rclcpp::CallbackGroup::SharedPtr srv_cg;
  rclcpp::TimerBase::SharedPtr timeout_timer;
  rclcpp::TimerBase::SharedPtr schedule_timer;
  rclcpp::TimerBase::SharedPtr pull_period_timer;

  bool reschedule_pull;

  bool do_pull_after_gcs;
  bool enable_partial_push;
  bool use_mission_item_int;
  bool mission_item_int_support_confirmed;

  const std::chrono::nanoseconds BOOTUP_TIME;
  rclcpp::Duration mission_list_timeout;
  rclcpp::Duration mission_wp_timeout;
  rclcpp::Duration mission_reschedule_time;
  int mission_retries_count;
  rclcpp::Duration pull_period;

  //! plan id of `waypoints` (MISSION_COUNT/MISSION_ACK opaque_id), 0 if unknown
  uint32_t waypoints_id;
  //! plan id of the pull in progress
  uint32_t recv_waypoints_id;
  //! the FCU's current plan id for our mission type (MISSION_CURRENT), 0 if unknown
  uint32_t fcu_plan_id;

  /* -*- rx handlers -*- */

  /**
   * @brief filters messages not suitable for that plugin
   */
  template<class MsgT>
  bool filter_message(const MsgT & m)
  {
    return m.mission_type != enum_value(mission_type);
  }

  /**
   * @brief checks for a sequence mismatch between a
   * MISSION_REQUEST(_INT) sequence and the current
   * waypoint that should be sent.
   * @param seq	The seq member of a MISSION_REQUEST(_INT)
   * @return		True if there is a sequence mismatch
   */
  template<class MsgT>
  bool sequence_mismatch(const MsgT & m)
  {
    if (m.seq != wp_cur_id && m.seq != wp_cur_id + 1) {
      RCLCPP_WARN(
        get_logger(), "%s: Seq mismatch, dropping %s (%d != %zu)", log_prefix,
        m.get_name().c_str(), m.seq, wp_cur_id);
      return true;
    }

    return false;
  }

  /**
   * @brief handle MISSION_ITEM mavlink msg
   * handles and stores mission items when pulling waypoints
   * @param msg     Received Mavlink msg
   * @param wpi     WaypointItem from msg
   */
  virtual void handle_mission_item(
    const mavlink::mavlink_message_t * msg,
    MISSION_ITEM & wpi,
    MTargetedFilter filter);

  /**
   * @brief handle MISSION_ITEM_INT mavlink msg
   * handles and stores mission items when pulling waypoints
   * @param msg     Received Mavlink msg
   * @param wpi     WaypointItemInt from msg
   */
  virtual void handle_mission_item_int(
    const mavlink::mavlink_message_t * msg,
    MISSION_ITEM_INT & wpi,
    MTargetedFilter filter);

  /**
   * @brief handle MISSION_REQUEST mavlink msg
   * handles and acts on mission request from FCU
   * @param msg     Received Mavlink msg
   * @param mreq    MISSION_REQUEST from msg
   */
  virtual void handle_mission_request(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::MISSION_REQUEST & mreq,
    MTargetedFilter filter);

  /**
   * @brief handle MISSION_REQUEST_INT mavlink msg
   * handles and acts on mission request from FCU
   * @param msg     Received Mavlink msg
   * @param mreq    MISSION_REQUEST_INT from msg
   */
  virtual void handle_mission_request_int(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::MISSION_REQUEST_INT & mreq,
    MTargetedFilter filter);

  /**
   * @brief handle MISSION_COUNT mavlink msg
   * Handles a mission count from FCU in a Waypoint Pull
   * Triggers a pull GCS seems to be requesting mission
   * @param msg     Received Mavlink msg
   * @param mcnt    MISSION_COUNT from msg
   */
  virtual void handle_mission_count(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::MISSION_COUNT & mcnt,
    MFilter filter);

  /**
   * @brief handle MISSION_ACK mavlink msg
   * Handles a MISSION_ACK which marks the end of a push, or a failure
   * @param msg     Received Mavlink msg
   * @param mack    MISSION_ACK from msg
   */
  virtual void handle_mission_ack(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::MISSION_ACK & mack,
    MTargetedFilter filter);

  /**
   * @brief handle MISSION_CURRENT mavlink msg
   * This confirms a SET_CUR action
   * @param msg     Received Mavlink msg
   * @param mcur    MISSION_CURRENT from msg
   */
  virtual void handle_mission_current(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::MISSION_CURRENT & mcur,
    MFilter filter);

  /**
   * @brief handle MISSION_ITEM_REACHED mavlink msg
   * @param msg     Received Mavlink msg
   * @param mitr    MISSION_ITEM_REACHED from msg
   */
  virtual void handle_mission_item_reached(
    const mavlink::mavlink_message_t * msg,
    mavlink::common::msg::MISSION_ITEM_REACHED & mitr,
    MFilter filter);

  /* -*- mid-level helpers -*- */

  /**
   * @brief Act on a timeout
   * Resend the message that may have been lost
   */
  void timeout_cb();

  //! @brief Callback for scheduled waypoint pull
  void scheduled_pull_cb()
  {
    lock_guard lock(mutex);

    // run once
    schedule_timer->cancel();

    if (wp_state != WP::IDLE) {
      /* try later */
      RCLCPP_DEBUG(get_logger(), "%s: busy, reschedule pull", log_prefix);
      schedule_pull(mission_reschedule_time.to_chrono<std::chrono::nanoseconds>());
      return;
    }

    RCLCPP_DEBUG(get_logger(), "%s: start scheduled pull", log_prefix);
    wp_state = WP::RXLIST;
    wp_count = 0;
    begin_recv();
    restart_timeout_timer();
    mission_request_list();
  }

  //! @brief Callback for the periodic pull, see `pull_period`
  void periodic_pull_cb()
  {
    lock_guard lock(mutex);

    // a transfer in progress restarts the countdown when it ends
    RCLCPP_DEBUG(get_logger(), "%s: periodic pull", log_prefix);
    pull_now();
  }

  //! @brief Start a pull, unless a transfer is in progress or the FCU is not connected
  void pull_now(void)
  {
    if (wp_state != WP::IDLE || !uas->is_connected()) {
      return;
    }

    wp_state = WP::RXLIST;
    wp_count = 0;
    begin_recv();
    restart_timeout_timer();
    mission_request_list();
  }

  //! @brief Is `waypoints` the FCU's current plan, as far as plan ids tell?
  bool list_is_current_plan(void)
  {
    return fcu_plan_id == 0 || waypoints_id == 0 || fcu_plan_id == waypoints_id;
  }

  //! @brief Can `wp_cur_active` be published with `waypoints`?
  bool current_in_list(void)
  {
    return list_is_current_plan() &&
           (wp_cur_active < waypoints.size() || (waypoints.empty() && wp_cur_active == 0));
  }

  //! @brief Restart the `pull_period` countdown
  void restart_pull_period(void)
  {
    if (pull_period_timer) {
      pull_period_timer->reset();
    }
  }

  //! @brief Send ACK back to FCU after pull
  void request_mission_done(void)
  {
    /* possibly not needed if count == 0 (QGC impl) */
    mission_ack(MRES::ACCEPTED);

    waypoints.swap(recv_waypoints);
    recv_waypoints.clear();
    waypoints_id = recv_waypoints_id;
    restart_pull_period();
    go_idle();
    list_receiving.notify_all();
    RCLCPP_INFO(get_logger(), "%s: mission received", log_prefix);
  }

  void begin_recv(void)
  {
    std::lock_guard<std::mutex> l(recv_cond_mutex);
    recv_active = true;
  }

  void begin_send(void)
  {
    std::lock_guard<std::mutex> l(send_cond_mutex);
    send_active = true;
  }

  void go_idle(void)
  {
    reschedule_pull = false;
    wp_state = WP::IDLE;
    timeout_timer->cancel();
    {
      std::lock_guard<std::mutex> l1(recv_cond_mutex);
      recv_active = false;
    }
    {
      std::lock_guard<std::mutex> l2(send_cond_mutex);
      send_active = false;
    }
  }

  void restart_timeout_timer(void)
  {
    wp_retries = mission_retries_count;
    restart_timeout_timer_int();
  }

  void restart_timeout_timer_int(void)
  {
    is_timedout = false;
    timeout_timer->reset();
  }

  void schedule_pull(const std::chrono::nanoseconds & dt)
  {
    if (schedule_timer) {
      schedule_timer->cancel();
      schedule_timer.reset();
    }

    schedule_timer = node->create_wall_timer(dt, std::bind(&MissionBase::scheduled_pull_cb, this));
  }

  //! @brief send a single waypoint to FCU
  template<class MsgT>
  void send_waypoint(size_t seq)
  {
    static_assert(
      std::is_same<MsgT, MISSION_ITEM>::value || std::is_same<MsgT,
      MISSION_ITEM_INT>::value, "wrong type");

    if (seq < send_waypoints.size()) {
      MsgT wpi{};

      auto wp_msg = send_waypoints.at(seq);
      wp_msg.seq = seq;
      wp_msg.mission_type = enum_value(mission_type);
      wp_msg.to_msg(wpi);

      RCLCPP_DEBUG_STREAM(get_logger(), log_prefix << ": send item " << wp_msg);
      mission_send(wpi);
    }
  }

  /**
   * @brief wait until a waypoint pull is complete.
   * Pull happens asynchronously, this function blocks until it is done.
   */
  bool wait_fetch_all()
  {
    std::unique_lock<std::mutex> lock(recv_cond_mutex);

    return list_receiving.wait_for(
      lock,
      mission_list_timeout.to_chrono<std::chrono::nanoseconds>(),
      [this]() {return !recv_active;}) && !is_timedout;
  }

  /**
   * @brief wait until a waypoint push is complete.
   * Push happens asynchronously, this function blocks until it is done.
   */
  bool wait_push_all()
  {
    std::unique_lock<std::mutex> lock(send_cond_mutex);

    return list_sending.wait_for(
      lock,
      mission_list_timeout.to_chrono<std::chrono::nanoseconds>(),
      [this]() {return !send_active;}) && !is_timedout;
  }

  //! @brief publish the updated waypoint list after operation
  virtual void publish_waypoints() = 0;

  //! @brief publish mission item reached seq
  virtual void publish_reached(const uint16_t seq) = 0;

  /**
   * @brief publish the mission state of a MISSION_CURRENT
   * Only called for MTYPE::MISSION; the default does nothing.
   */
  virtual void publish_mission_state(const mavlink::common::msg::MISSION_CURRENT & mcur)
  {
    (void)mcur;
  }

  /* -*- low-level send functions -*- */

  template<class MsgT>
  void mission_send(MsgT & wpi)
  {
    static_assert(
      std::is_same<MsgT, MISSION_ITEM>::value || std::is_same<MsgT,
      MISSION_ITEM_INT>::value, "wrong type");

    uas->msg_set_target(wpi);
    uas->send_message(wpi);
  }

  void mission_request(const uint16_t seq);
  void mission_request_int(const uint16_t seq);
  void mission_set_current(const uint16_t seq);
  void mission_request_list();
  void mission_count(const uint16_t cnt);
  void mission_write_partial_list(const uint16_t start_index, const uint16_t end_index);
  void mission_clear_all();
  void mission_ack(const MRES type);
};

}       // namespace plugin
}       // namespace mavros

#endif  // MAVROS__MISSION_PROTOCOL_BASE_HPP_
