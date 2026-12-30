#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <new>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "myactuator_rmd_hardware/drive_telemetry_buffer.hpp"
#include "myactuator_rmd_hardware/myactuator_rmd_hardware_interface.hpp"

// Global operator new override to count heap allocations strictly on threads
// where thread_local g_count_allocs is active.
namespace {

thread_local bool g_count_allocs = false;
std::atomic<std::uint64_t> g_tracked_alloc_count{0U};

void rt_alloc_guard_hook(bool active) noexcept {
  g_count_allocs = active;
}

}  // namespace

void* operator new(std::size_t size) {
  if (g_count_allocs) {
    g_tracked_alloc_count.fetch_add(1U, std::memory_order_relaxed);
  }
  if (size == 0U) {
    size = 1U;
  }
  void* ptr = std::malloc(size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

void* operator new[](std::size_t size) {
  return ::operator new(size);
}

void operator delete(void* ptr) noexcept {
  std::free(ptr);
}

void operator delete[](void* ptr) noexcept {
  std::free(ptr);
}

void operator delete(void* ptr, std::size_t) noexcept {
  std::free(ptr);
}

void operator delete[](void* ptr, std::size_t) noexcept {
  std::free(ptr);
}

namespace myactuator_rmd_hardware {
namespace {

class TestableMyActuatorHardware : public MyActuatorRmdHardwareInterface {
  public:
    using MyActuatorRmdHardwareInterface::EffortLoopStats;
    using MyActuatorRmdHardwareInterface::getEffortLoopStats;
    using MyActuatorRmdHardwareInterface::setRtAllocGuardHook;
    using MyActuatorRmdHardwareInterface::readDriveTelemetrySnapshot;
};

// Lightweight in-process SocketCAN responder for deterministic vcan testing.
class MockCanActuator {
  public:
    MockCanActuator(std::string ifname, std::uint32_t motor_id)
    : ifname_{std::move(ifname)}, motor_id_{motor_id} {}

    ~MockCanActuator() {
      stop();
    }

    bool start() {
      sock_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
      if (sock_ < 0) {
        return false;
      }
      struct ::ifreq ifr {};
      std::strncpy(ifr.ifr_name, ifname_.c_str(), IFNAMSIZ - 1);
      if (::ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
        ::close(sock_);
        sock_ = -1;
        return false;
      }
      struct ::can_filter filter {};
      filter.can_id = 0x140U + motor_id_;
      filter.can_mask = CAN_SFF_MASK;
      if (::setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
        ::close(sock_);
        sock_ = -1;
        return false;
      }
      struct ::timeval tv {};
      tv.tv_sec = 0;
      tv.tv_usec = 20000;
      (void)::setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

      struct ::sockaddr_can addr {};
      addr.can_family = AF_CAN;
      addr.can_ifindex = ifr.ifr_ifindex;
      if (::bind(sock_, reinterpret_cast<struct ::sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(sock_);
        sock_ = -1;
        return false;
      }

      stop_.store(false);
      thread_ = std::thread(&MockCanActuator::run, this);
      return true;
    }

    void stop() {
      stop_.store(true);
      if (thread_.joinable()) {
        thread_.join();
      }
      if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
      }
    }

    std::atomic<bool> silent{false};
    std::atomic<bool> drop_status1{false};
    std::atomic<int> status1_temp_c{38};
    std::atomic<int> feedback_temp_c{37};
    std::atomic<int> voltage_deci_v{482};  // 48.2 V
    std::atomic<bool> brake_released{true};
    std::atomic<std::uint16_t> error_code{0U};
    std::atomic<std::uint32_t> version_date{20250516U};
    std::atomic<std::uint64_t> status1_requests{0U};

  private:
    void run() {
      while (!stop_.load(std::memory_order_relaxed)) {
        struct ::can_frame req {};
        ssize_t const n = ::read(sock_, &req, sizeof(req));
        if (n != static_cast<ssize_t>(sizeof(req))) {
          continue;
        }
        if (silent.load(std::memory_order_relaxed)) {
          continue;
        }

        struct ::can_frame resp {};
        resp.can_id = 0x240U + motor_id_;
        resp.can_dlc = 8;
        std::uint8_t const cmd = req.data[0];
        resp.data[0] = cmd;

        switch (cmd) {
          case 0xB5: {
            char const model[7] = {'R', 'H', '3', '2', '-', '5', '0'};
            std::memcpy(&resp.data[1], model, 7);
            break;
          }
          case 0xB2: {
            std::uint32_t const ver = version_date.load(std::memory_order_relaxed);
            std::memcpy(&resp.data[4], &ver, sizeof(ver));
            break;
          }
          case 0xB3: {
            std::memcpy(&resp.data[4], &req.data[4], 4);
            break;
          }
          case 0x92: {
            std::int32_t const angle_cdeg = 1234;  // 12.34 deg
            std::memcpy(&resp.data[4], &angle_cdeg, sizeof(angle_cdeg));
            break;
          }
          case 0xA1:
          case 0x9C: {
            resp.data[1] = static_cast<std::uint8_t>(
              static_cast<std::int8_t>(feedback_temp_c.load(std::memory_order_relaxed)));
            std::int16_t const cur = 15;  // 0.15 A
            std::int16_t const spd = 0;
            std::int16_t const ang = 12;
            std::memcpy(&resp.data[2], &cur, sizeof(cur));
            std::memcpy(&resp.data[4], &spd, sizeof(spd));
            std::memcpy(&resp.data[6], &ang, sizeof(ang));
            break;
          }
          case 0x9A: {
            status1_requests.fetch_add(1U, std::memory_order_relaxed);
            if (drop_status1.load(std::memory_order_relaxed)) {
              continue;
            }
            resp.data[1] = static_cast<std::uint8_t>(
              static_cast<std::int8_t>(status1_temp_c.load(std::memory_order_relaxed)));
            resp.data[3] = brake_released.load(std::memory_order_relaxed) ? 1U : 0U;
            std::uint16_t const v = static_cast<std::uint16_t>(voltage_deci_v.load(std::memory_order_relaxed));
            std::uint16_t const ec = error_code.load(std::memory_order_relaxed);
            std::memcpy(&resp.data[4], &v, sizeof(v));
            std::memcpy(&resp.data[6], &ec, sizeof(ec));
            break;
          }
          case 0x80:
          case 0x81:
          default:
            break;
        }
        (void)::write(sock_, &resp, sizeof(resp));
      }
    }

    std::string ifname_;
    std::uint32_t motor_id_;
    int sock_{-1};
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

std::map<std::string, std::string> kv_to_map(
  const diagnostic_msgs::msg::DiagnosticStatus& msg) {
  std::map<std::string, std::string> out;
  for (auto const& kv : msg.values) {
    out[kv.key] = kv.value;
  }
  return out;
}

hardware_interface::HardwareInfo make_hw_info(
  std::string const& ifname, std::uint32_t actuator_id, std::string const& joint_name) {
  hardware_interface::HardwareInfo info;
  info.name = joint_name + "_actuator";
  info.type = "actuator";
  info.hardware_parameters["ifname"] = ifname;
  info.hardware_parameters["actuator_id"] = std::to_string(actuator_id);
  info.hardware_parameters["direction"] = "-1.0";
  info.hardware_parameters["torque_constant"] = "3.45";
  info.hardware_parameters["max_current"] = "15.0";
  info.hardware_parameters["cycle_time"] = "2";
  info.hardware_parameters["timeout"] = "0";
  info.hardware_parameters["telemetry_rate_hz"] = "1.0";

  hardware_interface::ComponentInfo joint;
  joint.name = joint_name;
  for (char const* iface : {
         hardware_interface::HW_IF_POSITION,
         hardware_interface::HW_IF_VELOCITY,
         hardware_interface::HW_IF_EFFORT}) {
    hardware_interface::InterfaceInfo ci;
    ci.name = iface;
    joint.command_interfaces.push_back(ci);
    hardware_interface::InterfaceInfo si;
    si.name = iface;
    joint.state_interfaces.push_back(si);
  }
  info.joints.push_back(joint);
  return info;
}

TEST(DriveTelemetryUnitTest, CopyTrimmedAsciiAndZeroAlloc) {
  g_tracked_alloc_count.store(0U, std::memory_order_relaxed);
  g_count_allocs = true;

  char buf[16] {};
  char const raw1[] = "  RH32-50   ";
  EXPECT_TRUE(copy_trimmed_ascii(buf, raw1, sizeof(raw1) - 1U));
  EXPECT_STREQ(buf, "RH32-50");

  char const raw2[] = {'X', '8', 'S', '2', '\0', ' ', '\0'};
  EXPECT_TRUE(copy_trimmed_ascii(buf, raw2, sizeof(raw2)));
  EXPECT_STREQ(buf, "X8S2");

  char const raw_empty[] = "   \t\r\n\0";
  EXPECT_FALSE(copy_trimmed_ascii(buf, raw_empty, sizeof(raw_empty)));
  EXPECT_STREQ(buf, "");

  EXPECT_FALSE(copy_trimmed_ascii(buf, nullptr, 5U));

  char small_buf[5] {};
  char const long_raw[] = "ABCDEFGH";
  EXPECT_TRUE(copy_trimmed_ascii(small_buf, long_raw, 8U));
  EXPECT_STREQ(small_buf, "ABCD");

  g_count_allocs = false;
  EXPECT_EQ(g_tracked_alloc_count.load(std::memory_order_relaxed), 0U);
}

TEST(DriveTelemetryUnitTest, ComputeStatus1IntervalTicks) {
  EXPECT_EQ(compute_status1_interval_ticks(1.0, std::chrono::milliseconds(2)), 500);
  EXPECT_EQ(compute_status1_interval_ticks(2.0, std::chrono::milliseconds(2)), 250);
  EXPECT_EQ(compute_status1_interval_ticks(0.05, std::chrono::milliseconds(2)), 10000);
  // Clamped to kMaxTelemetryRateHz (2.0 Hz)
  EXPECT_EQ(compute_status1_interval_ticks(10.0, std::chrono::milliseconds(2)), 250);
  // Disabled when <= 0, sub-floor positive (no int overflow/wrap), or non-finite
  EXPECT_EQ(compute_status1_interval_ticks(0.0, std::chrono::milliseconds(2)), 0);
  EXPECT_EQ(compute_status1_interval_ticks(-1.0, std::chrono::milliseconds(2)), 0);
  EXPECT_EQ(compute_status1_interval_ticks(0.049, std::chrono::milliseconds(2)), 0);
  EXPECT_EQ(compute_status1_interval_ticks(1e-10, std::chrono::milliseconds(2)), 0);
  EXPECT_EQ(compute_status1_interval_ticks(1e-300, std::chrono::milliseconds(2)), 0);
  EXPECT_EQ(
    compute_status1_interval_ticks(std::numeric_limits<double>::denorm_min(), std::chrono::milliseconds(2)),
    0);
  EXPECT_EQ(
    compute_status1_interval_ticks(std::numeric_limits<double>::quiet_NaN(), std::chrono::milliseconds(2)),
    0);
  EXPECT_EQ(
    compute_status1_interval_ticks(std::numeric_limits<double>::infinity(), std::chrono::milliseconds(2)),
    0);
  EXPECT_EQ(
    compute_status1_interval_ticks(-std::numeric_limits<double>::infinity(), std::chrono::milliseconds(2)),
    0);
  EXPECT_EQ(compute_status1_interval_ticks(1.0, std::chrono::milliseconds(0)), 0);
}

TEST(DriveTelemetryUnitTest, SeqlockConcurrentConsistencyAndZeroAlloc) {
  DriveTelemetryBuffer buffer;
  constexpr std::uint64_t kIterations = 100000U;
  std::atomic<bool> done{false};
  std::atomic<std::uint64_t> reads{0U};
  std::atomic<std::uint64_t> torn_reads{0U};

  DriveTelemetrySnapshot init {};
  init.status1_seq = 1U;
  init.version_date = 20250001U;
  init.status1_temperature_c = 1;
  init.bus_voltage_v = 41.0f;
  init.error_code = 1U;
  init.online = true;
  buffer.write(init);

  std::thread reader([&]() {
    DriveTelemetrySnapshot s {};
    std::uint64_t last_seq = 0U;
    while (!done.load(std::memory_order_acquire)) {
      if (buffer.try_read(s)) {
        reads.fetch_add(1U, std::memory_order_relaxed);
        std::uint64_t const k = s.status1_seq;
        bool const consistent =
          (k >= last_seq) &&
          (s.version_date == static_cast<std::uint32_t>(20250000U + k)) &&
          (s.status1_temperature_c == static_cast<std::int32_t>(k % 120U)) &&
          (s.bus_voltage_v == static_cast<float>(40U + (k % 16U))) &&
          (s.error_code == static_cast<std::uint16_t>(k & 0xFFFFU));
        if (!consistent) {
          torn_reads.fetch_add(1U, std::memory_order_relaxed);
        }
        last_seq = k;
      }
    }
  });

  g_tracked_alloc_count.store(0U, std::memory_order_relaxed);
  g_count_allocs = true;
  for (std::uint64_t k = 1U; k <= kIterations; ++k) {
    DriveTelemetrySnapshot s {};
    s.online = true;
    s.status1_valid = true;
    s.status1_seq = k;
    s.version_date = static_cast<std::uint32_t>(20250000U + k);
    s.status1_temperature_c = static_cast<std::int32_t>(k % 120U);
    s.bus_voltage_v = static_cast<float>(40U + (k % 16U));
    s.error_code = static_cast<std::uint16_t>(k & 0xFFFFU);
    buffer.write(s);
  }
  g_count_allocs = false;
  done.store(true, std::memory_order_release);
  reader.join();

  EXPECT_EQ(g_tracked_alloc_count.load(std::memory_order_relaxed), 0U);
  EXPECT_EQ(torn_reads.load(std::memory_order_relaxed), 0U);
  EXPECT_GT(reads.load(std::memory_order_relaxed), 0U);

  DriveTelemetrySnapshot final_snap {};
  ASSERT_TRUE(buffer.try_read(final_snap));
  EXPECT_EQ(final_snap.status1_seq, kIterations);
}

class DriveTelemetryHardwareTest : public ::testing::Test {
  protected:
    static void SetUpTestSuite() {
      if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
      }
    }

    static void TearDownTestSuite() {
      if (rclcpp::ok()) {
        rclcpp::shutdown();
      }
    }
};

TEST_F(DriveTelemetryHardwareTest, HostTorque500HzTimingZeroAllocAndFaultDropLifecycle) {
  char const* env_vcan = std::getenv("AGENT_VCAN");
  std::string const ifname = (env_vcan != nullptr && env_vcan[0] != '\0') ? env_vcan : "vcan0";
  if (::if_nametoindex(ifname.c_str()) == 0U) {
    GTEST_SKIP() << "vcan interface '" << ifname << "' is not present on this host";
  }

  MockCanActuator mock_motor{ifname, 1U};
  ASSERT_TRUE(mock_motor.start()) << "Failed to bind SocketCAN responder on " << ifname;

  auto listener = std::make_shared<rclcpp::Node>("test_drive_telemetry_listener");
  std::mutex msg_mutex;
  diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr latest_diag;
  auto sub = listener->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
    "/myactuator_rmd/drive_telemetry",
    rclcpp::QoS(10).reliable().durability_volatile(),
    [&](diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(msg_mutex);
      latest_diag = std::move(msg);
    });
  rclcpp::executors::SingleThreadedExecutor listener_exec;
  listener_exec.add_node(listener);

  TestableMyActuatorHardware hw;
  auto const info = make_hw_info(ifname, 1U, "azimuth_joint");
  ASSERT_EQ(hw.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.export_command_interfaces();
  auto state_ifaces = hw.export_state_interfaces();
  ASSERT_EQ(
    hw.prepare_command_mode_switch({"azimuth_joint/effort"}, {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    hw.perform_command_mode_switch({"azimuth_joint/effort"}, {}),
    hardware_interface::return_type::OK);

  // Wait for ENCODER_SETTLE_TIME (1.5 s) to complete and motor_state == ONLINE.
  auto const settle_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  DriveTelemetrySnapshot snap {};
  bool settled = false;
  while (std::chrono::steady_clock::now() < settle_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    if (hw.readDriveTelemetrySnapshot(snap) && snap.motor_state == kMotorStateOnline) {
      settled = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(settled) << "Motor did not reach ONLINE state after ENCODER_SETTLE_TIME";

  // Release hold latch with a fresh effort command so steady-state effort loop runs.
  for (auto& ci : cmd_ifaces) {
    if (ci.get_interface_name() == hardware_interface::HW_IF_EFFORT) {
      ci.set_value(0.05);
    }
  }
  ASSERT_EQ(
    hw.write(rclcpp::Time{0, 0}, rclcpp::Duration::from_seconds(0.002)),
    hardware_interface::return_type::OK);
  // Wait a couple cycles for hold latch release log to finish before enabling alloc guard.
  std::this_thread::sleep_for(std::chrono::milliseconds(20));

  // Enable RT heap allocation guard strictly on steady-state 500 Hz effort loop!
  g_tracked_alloc_count.store(0U, std::memory_order_relaxed);
  hw.setRtAllocGuardHook(&rt_alloc_guard_hook);

  auto const start_stats = hw.getEffortLoopStats();
  auto const run_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2600);
  while (std::chrono::steady_clock::now() < run_until) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  hw.setRtAllocGuardHook(nullptr);

  auto const end_stats = hw.getEffortLoopStats();
  std::uint64_t const delta_ticks = end_stats.ticks - start_stats.ticks;
  std::uint64_t const delta_status1 = end_stats.status1_ticks - start_stats.status1_ticks;
  std::uint64_t const delta_overruns = end_stats.overruns - start_stats.overruns;
  std::uint64_t const rt_allocs = g_tracked_alloc_count.load(std::memory_order_relaxed);

  double const max_io_us = static_cast<double>(end_stats.max_io_ns) / 1000.0;
  RecordProperty("effort_delta_ticks", std::to_string(delta_ticks));
  RecordProperty("effort_delta_status1_ticks", std::to_string(delta_status1));
  RecordProperty("effort_delta_overruns", std::to_string(delta_overruns));
  RecordProperty("effort_max_io_ns", std::to_string(end_stats.max_io_ns));
  RecordProperty("effort_rt_allocs", std::to_string(rt_allocs));
  std::cout << "[DriveTelemetryStats] delta_ticks=" << delta_ticks
            << " delta_status1=" << delta_status1
            << " overruns=" << delta_overruns
            << " max_io_us=" << max_io_us
            << " rt_allocs=" << rt_allocs << std::endl;

  EXPECT_GE(delta_ticks, 1200U) << "Expected ~1300 ticks at 500 Hz over 2.6 s";
  EXPECT_GE(delta_status1, 2U) << "Expected >= 2 interleaved 1 Hz 0x9A queries";
  EXPECT_EQ(delta_overruns, 0U) << "Cycle overrun detected in 500 Hz host_torque loop";
  EXPECT_LT(end_stats.max_io_ns, 2000000U)
    << "Max I/O duration exceeded 2000 us: " << (end_stats.max_io_ns / 1000.0) << " us";
  EXPECT_EQ(rt_allocs, 0U) << "Heap allocation detected on 500 Hz RT effort hot path";

  // Verify healthy DiagnosticStatus published on /myactuator_rmd/drive_telemetry.
  {
    std::lock_guard<std::mutex> lock(msg_mutex);
    ASSERT_NE(latest_diag, nullptr) << "No /myactuator_rmd/drive_telemetry received";
    EXPECT_EQ(latest_diag->name, "azimuth_joint");
    EXPECT_EQ(latest_diag->hardware_id, "RH32-50");
    EXPECT_EQ(latest_diag->level, diagnostic_msgs::msg::DiagnosticStatus::OK);
    auto const kvs = kv_to_map(*latest_diag);
    EXPECT_EQ(kvs.at("motor_id"), "1");
    EXPECT_EQ(kvs.at("online"), "true");
    EXPECT_EQ(kvs.at("motor_state"), "ONLINE");
    EXPECT_EQ(kvs.at("motor_model"), "RH32-50");
    EXPECT_EQ(kvs.at("version_date"), "20250516");
    EXPECT_EQ(kvs.at("status1_valid"), "true");
    EXPECT_EQ(kvs.at("bus_voltage_v"), "48.20");
    EXPECT_EQ(kvs.at("motor_temperature_c"), "38");
    EXPECT_EQ(kvs.at("feedback_temp_valid"), "true");
    EXPECT_EQ(kvs.at("feedback_temperature_c"), "37");
    EXPECT_EQ(kvs.at("brake_released"), "true");
    EXPECT_EQ(kvs.at("error_code"), "0x0000");
  }

  // Inject overtemperature fault on mock motor and verify DiagnosticStatus reflects it.
  mock_motor.status1_temp_c.store(85);
  mock_motor.error_code.store(0x1000U);
  auto const fault_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  bool saw_fault = false;
  while (std::chrono::steady_clock::now() < fault_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    {
      std::lock_guard<std::mutex> lock(msg_mutex);
      if (latest_diag) {
        auto const kvs = kv_to_map(*latest_diag);
        if (kvs.count("error_code") && kvs.at("error_code") == "0x1000") {
          EXPECT_EQ(latest_diag->level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
          EXPECT_EQ(kvs.at("motor_temperature_c"), "85");
          saw_fault = true;
          break;
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(saw_fault) << "Injected 0x1000 fault did not propagate to /myactuator_rmd/drive_telemetry";

  // Simulate motor going silent -> transitions to DROPPED / online=false.
  // Default SocketCAN receive timeout is 1 s * 5 consecutive errors + 1 s timer.
  mock_motor.silent.store(true);
  auto const drop_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(9);
  bool saw_dropped = false;
  while (std::chrono::steady_clock::now() < drop_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    {
      std::lock_guard<std::mutex> lock(msg_mutex);
      if (latest_diag) {
        auto const kvs = kv_to_map(*latest_diag);
        if (kvs.count("motor_state") && kvs.at("motor_state") == "DROPPED") {
          EXPECT_EQ(latest_diag->level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
          EXPECT_EQ(kvs.at("online"), "false");
          EXPECT_EQ(kvs.at("status1_valid"), "false");
          saw_dropped = true;
          break;
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(saw_dropped) << "Dropped motor did not transition to DROPPED on /myactuator_rmd/drive_telemetry";

  // Restore motor and verify clean reconnect + re-queried 0xB2 version date!
  mock_motor.error_code.store(0U);
  mock_motor.status1_temp_c.store(36);
  mock_motor.version_date.store(20250601U);
  mock_motor.silent.store(false);
  auto const reconnect_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
  bool saw_reconnected = false;
  while (std::chrono::steady_clock::now() < reconnect_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    {
      std::lock_guard<std::mutex> lock(msg_mutex);
      if (latest_diag) {
        auto const kvs = kv_to_map(*latest_diag);
        if (kvs.count("motor_state") && kvs.at("motor_state") == "ONLINE" &&
            kvs.count("version_date") && kvs.at("version_date") == "20250601" &&
            kvs.count("status1_valid") && kvs.at("status1_valid") == "true") {
          EXPECT_EQ(latest_diag->level, diagnostic_msgs::msg::DiagnosticStatus::OK);
          EXPECT_EQ(kvs.at("error_code"), "0x0000");
          saw_reconnected = true;
          break;
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(saw_reconnected) << "Reconnected motor did not refresh 0xB2 version and ONLINE telemetry";

  ASSERT_EQ(hw.on_cleanup(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  mock_motor.stop();
}

TEST_F(DriveTelemetryHardwareTest, DroppedStatus1BoundedWaitRollbackAndOnErrorReconfigure) {
  char const* env_vcan = std::getenv("AGENT_VCAN");
  std::string const ifname = (env_vcan != nullptr && env_vcan[0] != '\0') ? env_vcan : "vcan0";
  if (::if_nametoindex(ifname.c_str()) == 0U) {
    GTEST_SKIP() << "vcan interface '" << ifname << "' is not present on this host";
  }

  MockCanActuator mock_motor{ifname, 1U};
  ASSERT_TRUE(mock_motor.start()) << "Failed to bind SocketCAN responder on " << ifname;

  auto listener = std::make_shared<rclcpp::Node>("test_drive_status1_drop_listener");
  std::mutex msg_mutex;
  diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr latest_diag;
  auto sub = listener->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
    "/myactuator_rmd/drive_telemetry",
    rclcpp::QoS(10).reliable().durability_volatile(),
    [&](diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(msg_mutex);
      latest_diag = std::move(msg);
    });
  auto param_client_node = std::make_shared<rclcpp::Node>("test_drive_param_client");
  auto param_client = std::make_shared<rclcpp::SyncParametersClient>(param_client_node, "/motor_1_params");
  rclcpp::executors::SingleThreadedExecutor listener_exec;
  listener_exec.add_node(listener);

  TestableMyActuatorHardware hw;
  auto info = make_hw_info(ifname, 1U, "azimuth_joint");
  info.hardware_parameters["telemetry_rate_hz"] = "2.0";  // 500 ms interval
  ASSERT_EQ(hw.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.export_command_interfaces();
  auto state_ifaces = hw.export_state_interfaces();
  ASSERT_EQ(
    hw.prepare_command_mode_switch({"azimuth_joint/effort"}, {}),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    hw.perform_command_mode_switch({"azimuth_joint/effort"}, {}),
    hardware_interface::return_type::OK);

  // Wait for settle + valid status1
  auto const settle_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  DriveTelemetrySnapshot snap {};
  bool ready = false;
  while (std::chrono::steady_clock::now() < settle_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    if (hw.readDriveTelemetrySnapshot(snap) &&
        snap.motor_state == kMotorStateOnline &&
        snap.status1_valid) {
      ready = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(ready) << "Motor did not reach ONLINE with valid status1";

  // Release hold latch
  for (auto& ci : cmd_ifaces) {
    if (ci.get_interface_name() == hardware_interface::HW_IF_EFFORT) {
      ci.set_value(0.05);
    }
  }
  ASSERT_EQ(
    hw.write(rclcpp::Time{0, 0}, rclcpp::Duration::from_seconds(0.002)),
    hardware_interface::return_type::OK);

  // Drop ONLY 0x9A replies (0xA1 + 0x92 continue normally) across >= 3 cycles.
  auto const drop_start_time = std::chrono::steady_clock::now();
  auto const drop_start_stats = hw.getEffortLoopStats();
  mock_motor.drop_status1.store(true);

  auto const drop_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  bool cleared_on_sustained_errors = false;
  while (std::chrono::steady_clock::now() < drop_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    if (hw.readDriveTelemetrySnapshot(snap) &&
        snap.status1_errors >= 3U && !snap.status1_valid) {
      cleared_on_sustained_errors = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  auto const drop_end_stats = hw.getEffortLoopStats();
  double const drop_elapsed_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - drop_start_time).count();
  mock_motor.drop_status1.store(false);

  EXPECT_TRUE(cleared_on_sustained_errors)
    << "status1_valid was not cleared after 3 consecutive dropped 0x9A replies";
  EXPECT_EQ(snap.motor_state, kMotorStateOnline)
    << "Motor must remain ONLINE when only optional 0x9A replies are dropped";
  // Bounded 5 ms wait (well below 200 ms 0xB3 backstop and 1000 ms socket timeout).
  EXPECT_LT(drop_end_stats.max_io_ns, 50000000U)
    << "Dropped 0x9A stalled loop for " << (drop_end_stats.max_io_ns / 1e6) << " ms";
  // Confirm wakeup_time resync prevented any back-to-back burst flood after 5 ms timeout.
  std::uint64_t const drop_ticks = drop_end_stats.ticks - drop_start_stats.ticks;
  EXPECT_LE(drop_ticks, static_cast<std::uint64_t>(drop_elapsed_s * 600.0) + 20U)
    << "Loop burst-flooded after 0x9A timeout (" << drop_ticks << " ticks in " << drop_elapsed_s << " s)";

  // Recover 0x9A -> status1_valid becomes true again.
  auto const recover_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  bool recovered = false;
  while (std::chrono::steady_clock::now() < recover_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    if (hw.readDriveTelemetrySnapshot(snap) && snap.status1_valid) {
      recovered = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(recovered) << "status1_valid did not recover after 0x9A replies resumed";

  // Verify sub-floor positive telemetry_rate_hz is rejected, and 0.0 clears status1_valid!
  ASSERT_TRUE(param_client->wait_for_service(std::chrono::seconds(3)));
  auto const bad_res = param_client->set_parameters({rclcpp::Parameter("telemetry_rate_hz", 1e-5)});
  ASSERT_EQ(bad_res.size(), 1U);
  EXPECT_FALSE(bad_res[0].successful);

  auto const disable_res = param_client->set_parameters({rclcpp::Parameter("telemetry_rate_hz", 0.0)});
  ASSERT_EQ(disable_res.size(), 1U);
  EXPECT_TRUE(disable_res[0].successful);

  auto const rollback_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  bool cleared_on_rollback = false;
  while (std::chrono::steady_clock::now() < rollback_deadline) {
    listener_exec.spin_some(std::chrono::milliseconds(10));
    {
      std::lock_guard<std::mutex> lock(msg_mutex);
      if (latest_diag) {
        auto const kvs = kv_to_map(*latest_diag);
        if (kvs.count("status1_valid") && kvs.at("status1_valid") == "false" &&
            kvs.count("bus_voltage_v") && kvs.at("bus_voltage_v").empty()) {
          cleared_on_rollback = true;
          break;
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(cleared_on_rollback)
    << "Setting telemetry_rate_hz=0.0 did not clear status1_valid on /myactuator_rmd/drive_telemetry";

  // Verify on_error() -> on_configure() -> on_cleanup() never leaks or terminates.
  ASSERT_EQ(hw.on_error(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_cleanup(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  mock_motor.stop();
}

}  // namespace
}  // namespace myactuator_rmd_hardware
