/*
 * Copyright 2022 Sanket Sharma, Randy Mackay.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief Guided target plugin
 * @file guided_target.cpp
 * @author Randy Mackay <rmackay9@yahoo.com> , Sanket Sharma <sharma.sanket272@gmail.com>
 *
 * @addtogroup plugin
 * @{
 */

#include <cmath>
#include <mutex>
#include <optional>
#include <string>

#include <GeographicLib/Geocentric.hpp>

#include "tf2_eigen/tf2_eigen.hpp"
#include "rcpputils/asserts.hpp"
#include "mavros/mavros_uas.hpp"
#include "mavros/plugin.hpp"
#include "mavros/plugin_filter.hpp"
#include "mavros/qos.hpp"

#include "mavros_msgs/msg/position_target.hpp"
#include "mavros_msgs/msg/global_position_target.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geographic_msgs/msg/geo_point_stamped.hpp"
#include "geographic_msgs/msg/geo_pose_stamped.hpp"

namespace mavros
{
namespace extra_plugins
{
using namespace std::placeholders;      // NOLINT

/**
 * @brief guided target plugin
 * @plugin guided_target
 *
 * Send and receive setpoint positions from FCU controller.
 */
class GuidedTargetPlugin : public plugin::Plugin
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit GuidedTargetPlugin(plugin::UASPtr uas_)
  : Plugin(uas_, "guided_target")
  {
    enable_node_watch_parameters();

    // frame params:
    //! Frame id used for the published target.
    node_declare_and_watch_parameter(
      "frame_id", "map", [&](const rclcpp::Parameter & p) {
        std::lock_guard<std::mutex> lock(mutex);
        frame_id = p.as_string();
      });

    // Publish targets received from FCU

    //! Publish guided target from MAVLink POSITION_TARGET_GLOBAL_INT.
    setpointg_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", 10);


    // Subscriber for global origin (aka map origin).

    //! Subscribe to global position origin (map origin).
    gp_origin_sub = node->create_subscription<geographic_msgs::msg::GeoPointStamped>(
      "global_position/gp_origin", mavros::LatchedStateQoS(),
      std::bind(&GuidedTargetPlugin::gp_origin_cb, this, _1),
      mavros::NonIntraProcessSubscriptionOptions());
  }

  Subscriptions get_subscriptions() override
  {
    return {
      make_handler(&GuidedTargetPlugin::handle_position_target_global_int)
    };
  }

private:
  //! global position target from FCU
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr setpointg_pub;
  //! global origin LLA
  rclcpp::Subscription<geographic_msgs::msg::GeoPointStamped>::SharedPtr gp_origin_sub;

  //! Map origin in both representations
  struct Origin
  {
    Eigen::Vector3d lla;        //!< origin of map frame [deg, deg, m]
    Eigen::Vector3d ecef;       //!< geocentric origin [m]
  };

  //! Guards the state below: the origin and frame_id are written from the
  //! plugin node callbacks, the MAVLink handler runs on another thread.
  std::mutex mutex;
  std::optional<Origin> origin;
  std::string frame_id;

  //! last published target, to publish only changes (handler thread only)
  std::optional<Eigen::Vector2d> prev;

  /* -*- mid-level helpers -*- */

  /**
   * global origin in LLA
   */
  void gp_origin_cb(const geographic_msgs::msg::GeoPointStamped::ConstSharedPtr msg)
  {
    // global_position/gp_origin carries geodetic coordinates: degrees and meters
    // above the ellipsoid. Keep them as the ENU reference and derive ECEF.
    const Eigen::Vector3d lla(
      msg->position.latitude, msg->position.longitude, msg->position.altitude);
    if (!lla.allFinite() || std::abs(lla.x()) > 90.0 || std::abs(lla.y()) > 180.0) {
      RCLCPP_WARN(get_logger(), "GT: invalid global origin ignored");
      return;
    }

    Origin new_origin;
    new_origin.lla = lla;

    GeographicLib::Geocentric earth(GeographicLib::Constants::WGS84_a(),
      GeographicLib::Constants::WGS84_f());
    try {
      earth.Forward(
        lla.x(), lla.y(), lla.z(),
        new_origin.ecef.x(), new_origin.ecef.y(), new_origin.ecef.z());
    } catch (const std::exception & e) {
      RCLCPP_WARN_STREAM(get_logger(), "GT: Caught exception: " << e.what());
      return;
    }

    std::lock_guard<std::mutex> lock(mutex);
    origin = new_origin;
  }


  /* -*- rx handler -*- */

  /**
   * @brief handle POSITION_TARGET_GLOBAL_INT mavlink msg
   * handles and publishes position target received from FCU
   */
  void handle_position_target_global_int(
    const mavlink::mavlink_message_t * msg [[maybe_unused]],
    mavlink::common::msg::POSITION_TARGET_GLOBAL_INT & position_target,
    plugin::filter::SystemAndOk filter [[maybe_unused]])
  {
    using GPT = mavros_msgs::msg::GlobalPositionTarget;
    auto lg = get_logger();

    /* check if type_mask field ignores position*/
    if ((position_target.type_mask & (GPT::IGNORE_LATITUDE | GPT::IGNORE_LONGITUDE)) > 0) {
      RCLCPP_WARN_THROTTLE(lg, *get_clock(), 10000, "GT: lat and/or lon ignored");
      return;
    }

    const double lat = position_target.lat_int / 1E7;
    const double lon = position_target.lon_int / 1E7;
    if (std::abs(lat) > 90.0 || std::abs(lon) > 180.0) {
      RCLCPP_WARN_THROTTLE(lg, *get_clock(), 10000, "GT: target lat/lon out of range");
      return;
    }

    Origin map_origin;
    std::string pose_frame_id;
    {
      std::lock_guard<std::mutex> lock(mutex);

      /* check origin has been set */
      if (!origin) {
        RCLCPP_WARN_THROTTLE(
          lg, *get_clock(), 10000, "GT: PositionTargetGlobal dropped because no origin");
        return;
      }

      map_origin = *origin;
      pose_frame_id = frame_id;
    }

    /* convert lat/lon target to ECEF */
    Eigen::Vector3d pos_target_ecef {};         //!< local ECEF coordinates on map frame [m]
    GeographicLib::Geocentric earth(GeographicLib::Constants::WGS84_a(),
      GeographicLib::Constants::WGS84_f());
    try {
      // Only the horizontal position is published (z is forced to zero below)
      // and the datum of the target altitude depends on its coordinate frame,
      // so place the target at the origin altitude.
      earth.Forward(
        lat, lon, map_origin.lla.z(),
        pos_target_ecef.x(), pos_target_ecef.y(), pos_target_ecef.z());
    } catch (const std::exception & e) {
      RCLCPP_WARN_STREAM(lg, "Caught exception: " << e.what() << std::endl);
      return;
    }

    /* create position target PoseStamped message */
    auto pose = geometry_msgs::msg::PoseStamped();
    pose.header = uas->synchronized_header(pose_frame_id, position_target.time_boot_ms);
    pose.pose.orientation.w = 1.0;              // unit quaternion with no rotation

    /* convert ECEF target to ENU */
    const Eigen::Vector3d local_ecef = pos_target_ecef - map_origin.ecef;
    pose.pose.position = tf2::toMsg(ftf::transform_frame_ecef_enu(local_ecef, map_origin.lla));
    pose.pose.position.z = 0.0;                 // force z-axis to zero

    /* publish target */
    const Eigen::Vector2d target(pose.pose.position.x, pose.pose.position.y);
    if (!prev || target != *prev) {
      setpointg_pub->publish(pose);
    }

    prev = target;
  }
};
}       // namespace extra_plugins
}       // namespace mavros

#include <mavros/mavros_plugin_register_macro.hpp>  // NOLINT
MAVROS_PLUGIN_REGISTER(mavros::extra_plugins::GuidedTargetPlugin)
