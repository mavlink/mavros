/*
 * Copyright 2013,2014,2015,2021 Vladimir Ermakov.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief MAVROS Node
 * @file mavros_node.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 */

#include <cstring>
#include <string>
#include <memory>
#include <vector>

#include "mavros/mavros_router.hpp"
#include "mavros/mavros_uas.hpp"
#include "mavros/uas_executor.hpp"
#include "rclcpp/rclcpp.hpp"

/**
 * MAVROS Node is a transition helper, a component loader preconfigured
 * to work similar to mavros v1.
 */
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto exec = mavros::uas::make_executor(rclcpp::ExecutorOptions(), 2);

  rclcpp::NodeOptions options;
  // NOTE(vooon): when router and uas run in the same process the internal
  // MAVLink bus goes zero-copy; cross-process consumers fall back to DDS.
  options.use_intra_process_comms(true);

  std::string fcu_url, gcs_url, uas_url;
  std::string base_link_frame_id, odom_frame_id, map_frame_id;
  std::string signing_key;
  int tgt_system = 1, tgt_component = 1;
  int rt_sched_fifo_priority = 0;
  int signing_link_id = 0;
  bool accept_unsigned = false;

  auto node = std::make_shared<rclcpp::Node>("mavros_node", options);
  exec->add_node(node);

  node->declare_parameter("fcu_url", fcu_url);
  node->declare_parameter("gcs_url", gcs_url);
  node->declare_parameter("tgt_system", tgt_system);
  node->declare_parameter("tgt_component", tgt_component);
  node->declare_parameter("base_link_frame", base_link_frame_id);
  node->declare_parameter("map_frame", map_frame_id);
  node->declare_parameter("odom_frame", odom_frame_id);
  node->declare_parameter("rt_sched_fifo_priority", rt_sched_fifo_priority);
  node->declare_parameter("signing_key", signing_key);
  node->declare_parameter("signing_link_id", signing_link_id);
  node->declare_parameter("accept_unsigned", accept_unsigned);

  node->get_parameter("fcu_url", fcu_url);
  node->get_parameter("gcs_url", gcs_url);
  node->get_parameter("tgt_system", tgt_system);
  node->get_parameter("tgt_component", tgt_component);
  node->get_parameter("base_link_frame", base_link_frame_id);
  node->get_parameter("map_frame", map_frame_id);
  node->get_parameter("odom_frame", odom_frame_id);
  node->get_parameter("rt_sched_fifo_priority", rt_sched_fifo_priority);
  node->get_parameter("signing_key", signing_key);
  node->get_parameter("signing_link_id", signing_link_id);
  node->get_parameter("accept_unsigned", accept_unsigned);

  uas_url = mavros::utils::format("/uas%d", tgt_system);

  RCLCPP_INFO(node->get_logger(), "Starting mavros_node container");
  RCLCPP_INFO(node->get_logger(), "FCU URL: %s", fcu_url.c_str());
  RCLCPP_INFO(node->get_logger(), "GCS URL: %s", gcs_url.c_str());
  RCLCPP_INFO(node->get_logger(), "UAS Prefix: %s", uas_url.c_str());

  RCLCPP_INFO(node->get_logger(), "Starting mavros router node");
  // Overrides, not set_parameters(): the router starts its io thread in the constructor.
  if (rt_sched_fifo_priority > 0) {
    options.parameter_overrides().emplace_back("rt_sched_fifo_priority", rt_sched_fifo_priority);
  }

  auto router_node = std::make_shared<mavros::router::Router>(options, "mavros_router");
  exec->add_node(router_node);

  {
    std::vector<rclcpp::Parameter> router_params{};

    if (!signing_key.empty()) {
      router_params.emplace_back("signing_key", signing_key);
    }
    if (signing_link_id != 0) {
      router_params.emplace_back("signing_link_id", static_cast<int64_t>(signing_link_id));
    }
    if (accept_unsigned) {
      router_params.emplace_back("accept_unsigned", accept_unsigned);
    }
    if (fcu_url != "") {
      router_params.emplace_back("fcu_urls", std::vector<std::string>{fcu_url});
    }
    if (gcs_url != "") {
      router_params.emplace_back("gcs_urls", std::vector<std::string>{gcs_url});
    }
    router_params.emplace_back("uas_urls", std::vector<std::string>{uas_url});

    router_node->set_parameters(router_params);
  }

  RCLCPP_INFO(node->get_logger(), "Starting mavros uas node");
  auto uas_node = std::make_shared<mavros::uas::UAS>(
    options, "mavros", uas_url, tgt_system,
    tgt_component);
  exec->add_node(uas_node);

  {
    std::vector<rclcpp::Parameter> uas_params{};

    if (base_link_frame_id != "") {
      uas_params.emplace_back("base_link_frame_id", base_link_frame_id);
    }

    if (odom_frame_id != "") {
      uas_params.emplace_back("odom_frame_id", odom_frame_id);
    }

    if (map_frame_id != "") {
      uas_params.emplace_back("map_frame_id", map_frame_id);
    }
    uas_node->set_parameters(uas_params);
  }

  // Executor worker threads inherit the policy of the spinning thread.
  if (rt_sched_fifo_priority > 0) {
    int ret = mavconn::utils::set_this_thread_sched_fifo(rt_sched_fifo_priority);
    if (ret != 0) {
      RCLCPP_WARN(
        node->get_logger(), "mavros_node: SCHED_FIFO priority %d failed: %s",
        rt_sched_fifo_priority, std::strerror(ret));
    }
  }

  exec->spin();
  rclcpp::shutdown();
  return 0;
}
