// mavros
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief Router link-to-link forwarding benchmark
 * @file test_router_forward_benchmark.cpp
 *
 * Measures the path a telemetry message takes between an autopilot and a
 * ground station, with no ROS endpoint involved: UDP in, parse, route,
 * UDP out. Run manually to check for regressions:
 *   build/mavros/mavros-router-forward-benchmark
 *
 * io_user_ns and io_sys_ns are the CPU time of the router io thread per
 * message received from the autopilot: in the router and libmavconn, and in
 * the kernel for its system calls.
 */

#include <benchmark/benchmark.h>

#include <sys/resource.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/executors.hpp"
#include "rclcpp/rclcpp.hpp"
#include "mavconn/interface.hpp"
#include "mavros/mavros_router.hpp"

using namespace std::chrono_literals;  // NOLINT
using mavconn::utils::format;
using udp = asio::ip::udp;

namespace mavros
{
namespace router
{

static int udp_base()
{
  if (const char * env = std::getenv("MAVROS_TEST_UDP_BASE")) {
    return std::atoi(env);
  }
  return 15700;
}

struct CpuTime
{
  double user {0};
  double sys {0};
};

//! CPU time of the router io thread, asked from inside of it.
static CpuTime io_thread_cpu(Router & router)
{
  std::promise<CpuTime> result;
  auto future = result.get_future();

  asio::post(
    *router.get_shared_io(), [&result]() {
      rusage ru {};
      getrusage(RUSAGE_THREAD, &ru);
      result.set_value(
        CpuTime{
          ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6,
          ru.ru_stime.tv_sec + ru.ru_stime.tv_usec * 1e-6});
    });
  return future.get();
}

static std::vector<uint8_t> attitude_frame(uint8_t sysid, uint8_t compid, uint8_t seq)
{
  mavlink::common::msg::ATTITUDE att {};
  att.time_boot_ms = seq;
  att.roll = 0.1f;
  att.pitch = 0.2f;
  att.yaw = 0.3f;

  mavlink::mavlink_message_t mmsg {};
  mavlink::MsgMap mmap(mmsg);
  att.serialize(mmap);
  const auto & mi = att.get_message_info();
  mavlink::mavlink_status_t status {};
  status.current_tx_seq = seq;
  mavlink::mavlink_finalize_message_buffer(
    &mmsg, sysid, compid, &status, mi.min_length, mi.length, mi.crc_extra);

  std::vector<uint8_t> wire(MAVLINK_MAX_PACKET_LEN);
  wire.resize(mavlink::mavlink_msg_to_send_buffer(wire.data(), &mmsg));
  return wire;
}

class RouterForwardBenchmark : public benchmark::Fixture
{
public:
  void SetUp(const benchmark::State & state) override
  {
    rclcpp::init(0, nullptr);

    const int gcs_count = static_cast<int>(state.range(0));
    const int base = udp_base();

    // the autopilot talks to :base, ground stations listen on :base+10+n
    std::vector<std::string> gcs_urls;
    for (int g = 0; g < gcs_count; g++) {
      gcs_urls.push_back(
        format("udp://127.0.0.1:%d@127.0.0.1:%d", base + 100 + g, base + 10 + g));
    }

    router_ = std::make_shared<Router>("bench_forward_router");
    router_->set_parameters({
          rclcpp::Parameter(
            "fcu_urls", std::vector<std::string>{format("udp://127.0.0.1:%d@", base)}),
          rclcpp::Parameter("gcs_urls", gcs_urls),
          rclcpp::Parameter("uas_urls", std::vector<std::string>{}),
    });

    // the endpoints are opened by a timer of the node
    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(router_);
    spin_thread_ = std::thread([this]() {exec_->spin();});
    std::this_thread::sleep_for(1s);

    fcu_ = std::make_unique<udp::socket>(io_, udp::endpoint(asio::ip::address_v4::loopback(), 0));
    fcu_->connect(udp::endpoint(asio::ip::address_v4::loopback(), base));
    for (int g = 0; g < gcs_count; g++) {
      gcs_.push_back(
        std::make_unique<udp::socket>(
          io_, udp::endpoint(asio::ip::address_v4::loopback(), base + 10 + g)));
      gcs_.back()->set_option(asio::socket_base::receive_buffer_size(4 << 20));
      gcs_.back()->non_blocking(true);
    }

    for (int i = 0; i < 256; i++) {
      frames_.push_back(attitude_frame(1, 1, static_cast<uint8_t>(i)));
    }

    // warm up: the router learns the autopilot and builds its routes
    fcu_->send(asio::buffer(frames_[0]));
    std::this_thread::sleep_for(200ms);
    drain();
  }

  void TearDown(const benchmark::State &) override
  {
    exec_->cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    exec_.reset();
    router_.reset();
    gcs_.clear();
    fcu_.reset();
    frames_.clear();
    rclcpp::shutdown();
  }

  size_t drain()
  {
    size_t count = 0;
    std::array<uint8_t, 2048> buf;
    for (auto & sock : gcs_) {
      asio::error_code ec;
      while (sock->receive(asio::buffer(buf), 0, ec) > 0 && !ec) {
        count++;
      }
    }
    return count;
  }

  Router::SharedPtr router_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr exec_;
  std::thread spin_thread_;
  asio::io_context io_;
  std::unique_ptr<udp::socket> fcu_;
  std::vector<std::unique_ptr<udp::socket>> gcs_;
  std::vector<std::vector<uint8_t>> frames_;
};

BENCHMARK_DEFINE_F(RouterForwardBenchmark, fcu_to_gcs)(benchmark::State & state)
{
  const size_t batch = 64;
  const size_t expect = batch * gcs_.size();
  size_t sent = 0, received = 0;
  const auto cpu_start = io_thread_cpu(*router_);

  for (auto _ : state) {
    for (size_t i = 0; i < batch; i++) {
      fcu_->send(asio::buffer(frames_[(sent + i) % frames_.size()]));
    }
    sent += batch;

    size_t got = 0;
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (got < expect && std::chrono::steady_clock::now() < deadline) {
      const size_t n = drain();
      got += n;
      if (n == 0) {
        std::this_thread::yield();
      }
    }
    received += got;
  }

  const auto cpu = io_thread_cpu(*router_);
  state.SetItemsProcessed(static_cast<int64_t>(sent));
  state.counters["delivered"] = received / static_cast<double>(sent * gcs_.size());
  state.counters["io_user_ns"] = (cpu.user - cpu_start.user) * 1e9 / static_cast<double>(sent);
  state.counters["io_sys_ns"] = (cpu.sys - cpu_start.sys) * 1e9 / static_cast<double>(sent);
}

BENCHMARK_REGISTER_F(RouterForwardBenchmark, fcu_to_gcs)
->Arg(1)->Arg(4)
->Unit(benchmark::kMicrosecond)
->MinTime(3);

BENCHMARK_MAIN();

}   // namespace router
}   // namespace mavros
