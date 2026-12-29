#include "myactuator_rmd_hardware/myactuator_rmd_hardware_interface.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#if __has_include(<pthread.h>) && __has_include(<sched.h>)
  #include <pthread.h>
  #include <sched.h>
  #define MYACTUATOR_RMD_HARDWARE__THREAD_PRIORITY
#endif

#include <myactuator_rmd/can/exceptions.hpp>
#include <myactuator_rmd/exceptions.hpp>
#include <myactuator_rmd/protocol/command_type.hpp>
#include <myactuator_rmd/protocol/requests.hpp>
#include <myactuator_rmd/protocol/responses.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <hardware_interface/actuator_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <myactuator_rmd/actuator_interface.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>


#include "myactuator_rmd_hardware/conversions.hpp"
#include "myactuator_rmd_hardware/low_pass_filter.hpp"
#include "myactuator_rmd_hardware/velocity_estimators.hpp"


namespace myactuator_rmd_hardware {

  using CallbackReturn = MyActuatorRmdHardwareInterface::CallbackReturn;

  MyActuatorRmdHardwareInterface::~MyActuatorRmdHardwareInterface() {
    // If the controller manager is shutdown with Ctrl + C the on_deactivate methods won't be called!
    // We therefore shut down the actuator here.
    on_cleanup(rclcpp_lifecycle::State());
    return;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_configure(rclcpp_lifecycle::State const& /*previous_state*/) {
    // Guard against re-configure (e.g. after on_error): ensure no previous
    // async thread or parameter spin thread is still running before recreating them.
    if (async_thread_.joinable()) {
      stopAsyncThread();
    }
    stopParamNode();

    if (info_.hardware_parameters.find("ifname") != info_.hardware_parameters.end()) {
      ifname_ = info_.hardware_parameters["ifname"];
    } else {
      RCLCPP_FATAL(getLogger(), "Could not parse CAN interface name!");
      return CallbackReturn::ERROR;
    }
    if (info_.hardware_parameters.find("actuator_id") != info_.hardware_parameters.end()) {
      actuator_id_ = std::stoi(info_.hardware_parameters["actuator_id"]);
    } else {
      RCLCPP_FATAL(getLogger(), "Could not parse CAN actuator id!");
      return CallbackReturn::ERROR;
    }
    if (info_.hardware_parameters.find("direction") != info_.hardware_parameters.end()) {
      direction_sign_ = std::stod(info_.hardware_parameters["direction"]);
      if (direction_sign_ != 1.0 && direction_sign_ != -1.0) {
        RCLCPP_FATAL(getLogger(), "Hardware 'direction' must be +1.0 or -1.0, got '%f'!", direction_sign_);
        return CallbackReturn::ERROR;
      }
      RCLCPP_INFO(getLogger(), "Using mounting direction sign '%+.1f'.", direction_sign_);
    } else {
      direction_sign_ = 1.0;
      RCLCPP_INFO(getLogger(), "Mounting direction not set, defaulting to '%+.1f'.", direction_sign_);
    }
    if (info_.hardware_parameters.find("torque_constant") != info_.hardware_parameters.end()) {
      try {
        torque_constant_ = std::stod(info_.hardware_parameters["torque_constant"]);
      } catch (const std::exception& e) {
        RCLCPP_FATAL(getLogger(), "Could not parse hardware 'torque_constant' ('%s'): %s",
          info_.hardware_parameters["torque_constant"].c_str(), e.what());
        return CallbackReturn::ERROR;
      }
      if (!std::isfinite(torque_constant_) || torque_constant_ <= 0.0) {
        RCLCPP_FATAL(getLogger(), "Hardware 'torque_constant' must be finite and > 0.0, got '%f'!",
          torque_constant_);
        return CallbackReturn::ERROR;
      }
      RCLCPP_INFO(getLogger(), "Using torque_constant='%f' Nm/A.", torque_constant_);
    } else {
      torque_constant_ = std::numeric_limits<double>::quiet_NaN();
      RCLCPP_ERROR(getLogger(), "Could not parse torque constant, won't be able to use torque interface!");
    }
    // Per-actuator current clamp (A) applied after the Nm->A conversion in the
    // effort branch: the primary, kt-independent hard safety guard (ADR 0008).
    if (info_.hardware_parameters.find("max_current") != info_.hardware_parameters.end()) {
      try {
        max_current_ = std::stod(info_.hardware_parameters["max_current"]);
      } catch (const std::exception& e) {
        RCLCPP_FATAL(getLogger(), "Could not parse hardware 'max_current' ('%s'): %s",
          info_.hardware_parameters["max_current"].c_str(), e.what());
        return CallbackReturn::ERROR;
      }
      if (!std::isfinite(max_current_)) {
        RCLCPP_FATAL(getLogger(), "Hardware 'max_current' must be finite, got '%f'!", max_current_);
        return CallbackReturn::ERROR;
      }
      if (max_current_ <= 0.0) {
        RCLCPP_WARN(getLogger(), "max_current <= 0 ('%f' A): effort-branch current clamp is DISABLED!", max_current_);
      } else {
        RCLCPP_INFO(getLogger(), "Using effort current clamp max_current='%f' A.", max_current_);
      }
    } else {
      max_current_ = 15.0;
      RCLCPP_WARN(getLogger(), "max_current not set, defaulting to '%f' A (kt-independent hard current guard).", max_current_);
    }
    if (info_.hardware_parameters.find("max_velocity") != info_.hardware_parameters.end()) {
      max_velocity_ = std::stod(info_.hardware_parameters["max_velocity"]);
    } else {
      max_velocity_ = 720.0;
      RCLCPP_INFO(getLogger(), "Max velocity not set, defaulting to '%f'.", max_velocity_);
    }
    if (info_.hardware_parameters.find("velocity_alpha") != info_.hardware_parameters.end()) {
      auto const velocity_alpha {std::stod(info_.hardware_parameters["velocity_alpha"])};
      velocity_low_pass_filter_ = std::make_unique<LowPassFilter>(velocity_alpha);
      RCLCPP_INFO(getLogger(), "Using velocity low-pass filter with filter constant '%f'.", velocity_alpha);
    } else {
      velocity_low_pass_filter_ = nullptr;
      RCLCPP_INFO(getLogger(), "Not using velocity low-pass filter.");
    }
    if (info_.hardware_parameters.find("effort_alpha") != info_.hardware_parameters.end()) {
      auto const effort_alpha {std::stod(info_.hardware_parameters["effort_alpha"])};
      effort_low_pass_filter_ = std::make_unique<LowPassFilter>(effort_alpha);
      RCLCPP_INFO(getLogger(), "Using effort low-pass filter with filter constant '%f'.", effort_alpha);
    } else {
      effort_low_pass_filter_ = nullptr;
      RCLCPP_INFO(getLogger(), "Not using effort low-pass filter.");
    }
    if (info_.hardware_parameters.find("cycle_time") != info_.hardware_parameters.end()) {
      cycle_time_ = std::chrono::milliseconds(std::stol(info_.hardware_parameters["cycle_time"]));
    } else {
      cycle_time_ = std::chrono::milliseconds(2);
      RCLCPP_INFO(getLogger(), "Cycle time not set, defaulting to '%ld' ms.", cycle_time_.count());
    }
    if (info_.hardware_parameters.find("timeout") != info_.hardware_parameters.end()) {
      timeout_= std::chrono::milliseconds(std::stoi(info_.hardware_parameters["timeout"]));
    } else {
      timeout_ = std::chrono::milliseconds(0);
      RCLCPP_INFO(getLogger(), "Timeout not set, defaulting to '%ld' ms", timeout_.count());
    }
    if (timeout_ == std::chrono::milliseconds(0)) {
      RCLCPP_INFO(getLogger(), "Timeout set to 0ms, it will not be used!");
    }
    int parsed_cpr = 0;
    if (info_.hardware_parameters.find("encoder_counts_per_rev") != info_.hardware_parameters.end()) {
      try {
        parsed_cpr = std::stoi(info_.hardware_parameters["encoder_counts_per_rev"]);
      } catch (const std::exception& e) {
        RCLCPP_FATAL(getLogger(), "Could not parse hardware 'encoder_counts_per_rev' ('%s'): %s",
          info_.hardware_parameters["encoder_counts_per_rev"].c_str(), e.what());
        return CallbackReturn::ERROR;
      }
      if (parsed_cpr != 0 && (parsed_cpr < 1024 || parsed_cpr > 16777216)) {
        RCLCPP_FATAL(getLogger(),
          "Hardware 'encoder_counts_per_rev' must be 0 (0x92 0.01 deg) or in [1024, 16777216] (0x60), got %d!",
          parsed_cpr);
        return CallbackReturn::ERROR;
      }
    }
    encoder_counts_per_rev_.store(parsed_cpr, std::memory_order_relaxed);
    if (parsed_cpr > 0) {
      RCLCPP_INFO(getLogger(),
        "Using 0x60 multi-turn encoder feedback (%d counts/rev = %.6f deg/LSB).",
        parsed_cpr, 360.0 / static_cast<double>(parsed_cpr));
    } else {
      RCLCPP_INFO(getLogger(), "Using 0x92 multi-turn angle feedback (0.01 deg/LSB).");
    }
    if (info_.hardware_parameters.find("telemetry_rate_hz") != info_.hardware_parameters.end()) {
      try {
        telemetry_rate_hz_ = std::stod(info_.hardware_parameters["telemetry_rate_hz"]);
      } catch (const std::exception& e) {
        RCLCPP_FATAL(getLogger(), "Could not parse hardware 'telemetry_rate_hz' ('%s'): %s",
          info_.hardware_parameters["telemetry_rate_hz"].c_str(), e.what());
        return CallbackReturn::ERROR;
      }
      if (!std::isfinite(telemetry_rate_hz_)) {
        RCLCPP_FATAL(getLogger(), "Hardware 'telemetry_rate_hz' must be finite, got '%f'!",
          telemetry_rate_hz_);
        return CallbackReturn::ERROR;
      }
      if (telemetry_rate_hz_ > kMaxTelemetryRateHz) {
        RCLCPP_WARN(getLogger(),
          "Hardware 'telemetry_rate_hz' (%.2f Hz) exceeds %.2f Hz cap; clamping to %.2f Hz.",
          telemetry_rate_hz_, kMaxTelemetryRateHz, kMaxTelemetryRateHz);
        telemetry_rate_hz_ = kMaxTelemetryRateHz;
      } else if (telemetry_rate_hz_ <= 0.0) {
        telemetry_rate_hz_ = 0.0;
        RCLCPP_WARN(getLogger(), "telemetry_rate_hz <= 0: 0x9A drive telemetry polling is DISABLED.");
      } else if (telemetry_rate_hz_ < kMinTelemetryRateHz) {
        RCLCPP_WARN(getLogger(),
          "Hardware 'telemetry_rate_hz' (%g Hz) is below %.2f Hz minimum; disabling 0x9A polling.",
          telemetry_rate_hz_, kMinTelemetryRateHz);
        telemetry_rate_hz_ = 0.0;
      } else {
        RCLCPP_INFO(getLogger(), "Using 0x9A drive telemetry rate '%.2f' Hz.", telemetry_rate_hz_);
      }
    } else {
      telemetry_rate_hz_ = kDefaultTelemetryRateHz;
      RCLCPP_INFO(getLogger(), "telemetry_rate_hz not set, defaulting to '%.2f' Hz.", telemetry_rate_hz_);
    }
    status1_interval_ticks_.store(
      compute_status1_interval_ticks(telemetry_rate_hz_, cycle_time_), std::memory_order_relaxed);

    driver_ = std::make_unique<TimedCanDriver>(ifname_);
    actuator_interface_ = std::make_unique<myactuator_rmd::ActuatorInterface>(*driver_, actuator_id_);
    motion_driver_ = std::make_unique<myactuator_rmd::motion_mode::CanDriver>(ifname_);
    motion_actuator_interface_ = std::make_unique<myactuator_rmd::motion_mode::ActuatorInterface>(*motion_driver_, actuator_id_);
    if (!actuator_interface_) {
      RCLCPP_INFO(getLogger(), "Failed to create actuator interface!");
      return CallbackReturn::ERROR;
    }
    if (!motion_actuator_interface_) {
      RCLCPP_INFO(getLogger(), "Failed to create motion mode actuator interface!");
      return CallbackReturn::ERROR;
    }

    telemetry_snapshot_ = DriveTelemetrySnapshot{};
    telemetry_snapshot_.motor_state = kMotorStateNeverOnline;
    effort_ticks_.store(0U, std::memory_order_relaxed);
    effort_overruns_.store(0U, std::memory_order_relaxed);
    effort_max_io_ns_.store(0U, std::memory_order_relaxed);
    effort_status1_ticks_.store(0U, std::memory_order_relaxed);

    try {
      std::string const motor_model {actuator_interface_->getMotorModel()};
      telemetry_snapshot_.model_valid = copy_trimmed_ascii(
        telemetry_snapshot_.motor_model, motor_model.data(), motor_model.size());
      RCLCPP_INFO(getLogger(), "Started actuator interface for actuator model '%s'!",
        telemetry_snapshot_.model_valid ? telemetry_snapshot_.motor_model : motor_model.c_str());
      motor_online_.store(true);
      telemetry_snapshot_.online = true;

      // Query firmware version date (0xB2) once at bring-up; failure must not
      // prevent motor startup.
      try {
        std::uint32_t const ver {actuator_interface_->getVersionDate()};
        telemetry_snapshot_.version_date = ver;
        telemetry_snapshot_.version_valid = (ver != 0U);
        RCLCPP_INFO(getLogger(), "Motor %u firmware version date (0xB2): %u", actuator_id_, ver);
      } catch (const std::exception& ver_e) {
        RCLCPP_WARN(getLogger(),
          "Motor %u failed to read firmware version date (0xB2) at startup (%s); continuing without version",
          actuator_id_, ver_e.what());
        telemetry_snapshot_.version_date = 0U;
        telemetry_snapshot_.version_valid = false;
        try {
          actuator_interface_->flushReceiveBuffer();
        } catch (...) {
        }
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(getLogger(), "Motor %u not responding at startup (%s), will probe in background",
        actuator_id_, e.what());
      motor_online_.store(false);
      motor_first_reading_valid_.store(false);
      telemetry_snapshot_.online = false;
      telemetry_snapshot_.motor_state = kMotorStateNeverOnline;
    }
    telemetry_buffer_.write(telemetry_snapshot_);
    // Parse 1-Euro filter parameters from URDF hardware parameters
    double oe_min_cutoff = 1.0;
    double oe_beta = 5.0;
    double oe_d_cutoff = 1.0;
    if (info_.hardware_parameters.find("velocity_min_cutoff") != info_.hardware_parameters.end()) {
      oe_min_cutoff = std::stod(info_.hardware_parameters["velocity_min_cutoff"]);
    }
    if (info_.hardware_parameters.find("velocity_beta") != info_.hardware_parameters.end()) {
      oe_beta = std::stod(info_.hardware_parameters["velocity_beta"]);
    }
    if (info_.hardware_parameters.find("velocity_d_cutoff") != info_.hardware_parameters.end()) {
      oe_d_cutoff = std::stod(info_.hardware_parameters["velocity_d_cutoff"]);
    }
    RCLCPP_INFO(getLogger(), "1-Euro velocity filter: min_cutoff=%.2f Hz, beta=%.2f, d_cutoff=%.2f Hz",
      oe_min_cutoff, oe_beta, oe_d_cutoff);

    // Create 1-Euro velocity estimator
    double const dt_s = cycle_time_.count() / 1000.0;
    velocity_estimator_ = std::make_unique<OneEuroEstimator>(dt_s, oe_min_cutoff, oe_beta, oe_d_cutoff);

    // Create parameter node for runtime tuning and non-RT drive telemetry
    auto const id_str = std::to_string(actuator_id_);
    param_node_ = rclcpp::Node::make_shared("motor_" + id_str + "_params");
    motion_debug_pub_ = param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "motor_" + id_str + "_motion_raw", 10);
    raw_encoder_pub_ = param_node_->create_publisher<sensor_msgs::msg::JointState>(
      "motor_" + id_str + "_encoder_raw", 10);
    drive_telemetry_pub_ = param_node_->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "/myactuator_rmd/drive_telemetry", rclcpp::QoS(10).reliable().durability_volatile());
    param_node_->declare_parameter("velocity_min_cutoff", oe_min_cutoff);
    param_node_->declare_parameter("velocity_beta", oe_beta);
    param_node_->declare_parameter("velocity_d_cutoff", oe_d_cutoff);
    param_node_->declare_parameter("encoder_counts_per_rev", parsed_cpr);
    param_node_->declare_parameter("telemetry_rate_hz", telemetry_rate_hz_);
    param_callback_handle_ = param_node_->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        // Validate before applying any update.
        for (auto const& p : params) {
          if (p.get_name() == "encoder_counts_per_rev") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
              result.successful = false;
              result.reason = "encoder_counts_per_rev must be an integer";
              return result;
            }
            auto const cpr = p.as_int();
            if (cpr != 0 && (cpr < 1024 || cpr > 16777216)) {
              result.successful = false;
              result.reason = "encoder_counts_per_rev must be 0 or in [1024, 16777216]";
              return result;
            }
          } else if (p.get_name() == "telemetry_rate_hz") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
                p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
              result.successful = false;
              result.reason = "telemetry_rate_hz must be numeric";
              return result;
            }
            double const rate = (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
              ? static_cast<double>(p.as_int())
              : p.as_double();
            bool const valid_rate = std::isfinite(rate) &&
              (rate == 0.0 || (rate >= kMinTelemetryRateHz && rate <= kMaxTelemetryRateHz));
            if (!valid_rate) {
              result.successful = false;
              result.reason = "telemetry_rate_hz must be 0.0 (disabled) or finite within [0.05, 2.0] Hz";
              return result;
            }
          }
        }
        for (auto const& p : params) {
          if (p.get_name() == "velocity_min_cutoff") {
            velocity_estimator_->setMinCutoff(p.as_double());
            RCLCPP_INFO(getLogger(), "Motor %u velocity_min_cutoff set to %.2f", actuator_id_, p.as_double());
          } else if (p.get_name() == "velocity_beta") {
            velocity_estimator_->setBeta(p.as_double());
            RCLCPP_INFO(getLogger(), "Motor %u velocity_beta set to %.2f", actuator_id_, p.as_double());
          } else if (p.get_name() == "velocity_d_cutoff") {
            velocity_estimator_->setDCutoff(p.as_double());
            RCLCPP_INFO(getLogger(), "Motor %u velocity_d_cutoff set to %.2f", actuator_id_, p.as_double());
          } else if (p.get_name() == "encoder_counts_per_rev") {
            int const cpr = static_cast<int>(p.as_int());
            encoder_counts_per_rev_.store(cpr, std::memory_order_relaxed);
            RCLCPP_INFO(getLogger(), "Motor %u encoder_counts_per_rev set to %d (%s)",
              actuator_id_, cpr, cpr > 0 ? "0x60 counts" : "0x92 0.01 deg");
          } else if (p.get_name() == "telemetry_rate_hz") {
            double const rate = (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
              ? static_cast<double>(p.as_int())
              : p.as_double();
            int const interval = compute_status1_interval_ticks(rate, cycle_time_);
            status1_interval_ticks_.store(interval, std::memory_order_relaxed);
            RCLCPP_INFO(getLogger(), "Motor %u telemetry_rate_hz set to %.2f Hz (interval=%d ticks)",
              actuator_id_, rate, interval);
          }
        }
        return result;
      });
    drive_telemetry_timer_ = param_node_->create_wall_timer(
      std::chrono::seconds(1), [this]() { publishDriveTelemetry(); });

    // Spin param node in background thread for runtime parameter updates and 1 Hz telemetry
    param_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    param_executor_->add_node(param_node_);
    param_spin_thread_ = std::thread([this]() {
      param_executor_->spin();
    });

    // A (re)configure starts a fresh async thread with fresh trust bookkeeping;
    // the shared flags must not carry a previous configuration's "trusted".
    motor_first_reading_valid_.store(false);
    async_motor_state_.store(kMotorStateNeverOnline);
    stop_async_thread_.store(false);
    if (!startAsyncThread(cycle_time_)) {
      RCLCPP_FATAL(getLogger(), "Failed to start async thread!");
      stopParamNode();
      return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
  }

  void MyActuatorRmdHardwareInterface::stopParamNode() {
    if (drive_telemetry_timer_) {
      drive_telemetry_timer_->cancel();
    }
    if (param_executor_) {
      param_executor_->cancel();
    }
    if (param_spin_thread_.joinable()) {
      param_spin_thread_.join();
    }
    drive_telemetry_timer_.reset();
    drive_telemetry_pub_.reset();
    motion_debug_pub_.reset();
    raw_encoder_pub_.reset();
    param_callback_handle_.reset();
    if (param_executor_ && param_node_) {
      param_executor_->remove_node(param_node_);
    }
    param_executor_.reset();
    param_node_.reset();
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_cleanup(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    stopParamNode();
    stopActuatorSafely(true, "on_cleanup");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_shutdown(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    stopParamNode();
    stopActuatorSafely(true, "on_shutdown");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_activate(rclcpp_lifecycle::State const& /*previous_state*/) {
    // on_deactivate stops the async thread; a later activate must restart it,
    // through the settle guard and hold latch again (fresh locals), or the motor
    // would sit with no loop while motor_state kept its last value.
    if (!async_thread_.joinable()) {
      motor_first_reading_valid_.store(false);
      stop_async_thread_.store(false);
      if (!startAsyncThread(cycle_time_)) {
        RCLCPP_FATAL(getLogger(), "Failed to restart async thread on activate!");
        return CallbackReturn::ERROR;
      }
    }
    RCLCPP_INFO(getLogger(), "Actuator successfully started!");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_deactivate(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    // No loop is running from here on: the position is no longer live.
    motor_first_reading_valid_.store(false);
    async_motor_state_.store(kMotorStateDropped);
    telemetry_snapshot_.online = false;
    telemetry_snapshot_.motor_state = kMotorStateDropped;
    telemetry_snapshot_.status1_valid = false;
    telemetry_snapshot_.feedback_temp_valid = false;
    telemetry_buffer_.write(telemetry_snapshot_);
    stopActuatorSafely(false, "on_deactivate");
    return CallbackReturn::SUCCESS;
  }
  
  CallbackReturn MyActuatorRmdHardwareInterface::on_error(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    stopParamNode();
    stopActuatorSafely(false, "on_error");
    if (actuator_interface_) {
      try {
        actuator_interface_->reset();
        RCLCPP_INFO(getLogger(), "Actuator reset!");
      } catch (const std::exception& e) {
        RCLCPP_ERROR(getLogger(), "Motor %u: reset failed in on_error: %s", actuator_id_, e.what());
      }
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_init(hardware_interface::HardwareInfo const& info) {
    if (hardware_interface::ActuatorInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }

    position_state_ = 0.0;
    velocity_state_ = 0.0;
    effort_state_ = 0.0;
    position_command_ = 0.0;
    velocity_command_ = 0.0;
    effort_command_ = 0.0;
    motion_p_command_ = 0.0;
    motion_v_command_ = 0.0;
    motion_kp_command_ = 0.0;
    motion_kd_command_ = 0.0;
    motion_tff_command_ = 0.0;

    position_interface_running_.store(false);
    velocity_interface_running_.store(false);
    effort_interface_running_.store(false);
    motion_interface_running_.store(false);

    if (info_.joints.size() != 1) {
      RCLCPP_FATAL(getLogger(), "Expected a single joint but got %zu joints.", info_.joints.size());
      return CallbackReturn::ERROR;
    }
    hardware_interface::ComponentInfo const& joint = info_.joints.at(0);
    // Accept at least the standard three command interfaces; allow extra motion_* ones
    bool has_pos{false}, has_vel{false}, has_eff{false};
    for (auto const &ci : joint.command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_POSITION) has_pos = true;
      else if (ci.name == hardware_interface::HW_IF_VELOCITY) has_vel = true;
      else if (ci.name == hardware_interface::HW_IF_EFFORT) has_eff = true;
      // allow custom motion_* interfaces if present; no strict check here
    }
    if (!(has_pos && has_vel && has_eff)) {
      RCLCPP_FATAL(getLogger(),
        "Joint '%s' must expose position, velocity, and effort command interfaces.",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 3) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has %zu state interfaces. 3 expected.",
        joint.name.c_str(), joint.state_interfaces.size()
      );
      return CallbackReturn::ERROR;
    }
    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has unexpected state interface '%s'. Expected '%s'",
        joint.name.c_str(), joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION
      );
      return CallbackReturn::ERROR;
    }
    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has unexpected state interface '%s'. Expected '%s'",
        joint.name.c_str(), joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY
      );
      return CallbackReturn::ERROR;
    }
    if (joint.state_interfaces[2].name != hardware_interface::HW_IF_EFFORT) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has unexpected state interface '%s'. Expected '%s'",
        joint.name.c_str(), joint.state_interfaces[2].name.c_str(), hardware_interface::HW_IF_EFFORT
      );
      return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> MyActuatorRmdHardwareInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces {};
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_POSITION, &position_state_)
    );
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_VELOCITY, &velocity_state_)
    );
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_EFFORT, &effort_state_)
    );
    // Liveness for halodyne_core (see MOTOR_STATE_INTERFACE_NAME). Exported in
    // addition to the URDF-declared position/velocity/effort; the joint state
    // broadcaster carries it on /dynamic_joint_states.
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints.at(0).name, MOTOR_STATE_INTERFACE_NAME, &motor_state_));
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface> MyActuatorRmdHardwareInterface::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces {};
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_POSITION, &position_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_VELOCITY, &velocity_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_EFFORT, &effort_command_)
    );
    // Optional motion mode command interfaces (position, velocity, kp, kd, torque_ff)
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, "motion_p", &motion_p_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, "motion_v", &motion_v_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, "motion_kp", &motion_kp_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, "motion_kd", &motion_kd_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, "motion_tff", &motion_tff_command_)
    );
    return command_interfaces;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::prepare_command_mode_switch(
    std::vector<std::string> const& start_interfaces, std::vector<std::string> const& stop_interfaces) {
    bool position_interface_claimed {position_interface_running_.load()};
    bool velocity_interface_claimed {velocity_interface_running_.load()};
    bool effort_interface_claimed {effort_interface_running_.load()};
    bool motion_interface_claimed {motion_interface_running_.load()};

    for (auto const& stop_interface: stop_interfaces) {
      if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        position_interface_claimed = false;
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        velocity_interface_claimed = false;
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        effort_interface_claimed = false;
      } else if (stop_interface == info_.joints.at(0).name + "/motion_p" ||
                 stop_interface == info_.joints.at(0).name + "/motion_v" ||
                 stop_interface == info_.joints.at(0).name + "/motion_kp" ||
                 stop_interface == info_.joints.at(0).name + "/motion_kd" ||
                 stop_interface == info_.joints.at(0).name + "/motion_tff") {
        motion_interface_claimed = false;
      }
    }

    // Count motion_* interfaces that are requested to start
    std::size_t motion_start_count {0};
    for (auto const &start_interface : start_interfaces) {
      if (start_interface == info_.joints.at(0).name + "/motion_p" ||
          start_interface == info_.joints.at(0).name + "/motion_v" ||
          start_interface == info_.joints.at(0).name + "/motion_kp" ||
          start_interface == info_.joints.at(0).name + "/motion_kd" ||
          start_interface == info_.joints.at(0).name + "/motion_tff") {
        ++motion_start_count;
      }
    }

    for (auto const& start_interface: start_interfaces) {
      if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        if (velocity_interface_claimed || effort_interface_claimed) {
          RCLCPP_ERROR(getLogger(), "Can't claim position interface: Conflicting interface!");
          return hardware_interface::return_type::ERROR;
        }
        if (motion_interface_claimed || motion_start_count > 0) {
          RCLCPP_ERROR(getLogger(), "Can't claim position interface: Conflicts with motion interfaces!");
          return hardware_interface::return_type::ERROR;
        }
        position_interface_claimed = true;
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        if (position_interface_claimed || effort_interface_claimed) {
          RCLCPP_ERROR(getLogger(), "Can't claim velocity interface: Conflicting interface!");
          return hardware_interface::return_type::ERROR;
        }
        if (motion_interface_claimed || motion_start_count > 0) {
          RCLCPP_ERROR(getLogger(), "Can't claim velocity interface: Conflicts with motion interfaces!");
          return hardware_interface::return_type::ERROR;
        }
        velocity_interface_claimed = true;
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        if (!std::isfinite(torque_constant_) || torque_constant_ <= 0.0) {
          RCLCPP_ERROR(getLogger(), "Can't claim effort interface: Invalid torque constant ('%f')!",
            torque_constant_);
          return hardware_interface::return_type::ERROR;
        } else if (!std::isfinite(max_current_)) {
          RCLCPP_ERROR(getLogger(), "Can't claim effort interface: Invalid max_current ('%f')!",
            max_current_);
          return hardware_interface::return_type::ERROR;
        } else if (position_interface_claimed || velocity_interface_claimed) {
          RCLCPP_ERROR(getLogger(), "Can't claim effort interface: Conflicting interface!");
          return hardware_interface::return_type::ERROR;
        }
        if (motion_interface_claimed || motion_start_count > 0) {
          RCLCPP_ERROR(getLogger(), "Can't claim effort interface: Conflicts with motion interfaces!");
          return hardware_interface::return_type::ERROR;
        }
        effort_interface_claimed = true;
      }
    }

    if (motion_start_count > 0) {
      if (motion_start_count != 5) {
        RCLCPP_ERROR(getLogger(), "Must claim all 5 motion_* interfaces together (p, v, kp, kd, tff)!");
        return hardware_interface::return_type::ERROR;
      }
      if (position_interface_claimed || velocity_interface_claimed || effort_interface_claimed) {
        RCLCPP_ERROR(getLogger(), "Can't claim motion interfaces: Conflicting standard interface claimed!");
        return hardware_interface::return_type::ERROR;
      }
      motion_interface_claimed = true;
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::perform_command_mode_switch(
    std::vector<std::string> const& start_interfaces, std::vector<std::string> const& stop_interfaces) {
    for (auto const& stop_interface: stop_interfaces) {
      if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        position_interface_running_.store(false);
        RCLCPP_INFO(getLogger(), "Stopping position interface...");
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        velocity_interface_running_.store(false);
        RCLCPP_INFO(getLogger(), "Stopping velocity interface...");
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        effort_interface_running_.store(false);
        RCLCPP_INFO(getLogger(), "Stopping effort interface...");
      } else if (stop_interface == info_.joints.at(0).name + "/motion_p" ||
                 stop_interface == info_.joints.at(0).name + "/motion_v" ||
                 stop_interface == info_.joints.at(0).name + "/motion_kp" ||
                 stop_interface == info_.joints.at(0).name + "/motion_kd" ||
                 stop_interface == info_.joints.at(0).name + "/motion_tff") {
        motion_interface_running_.store(false);
        RCLCPP_INFO(getLogger(), "Stopping motion interfaces...");
      }
    }

    std::size_t motion_start_count {0};
    for (auto const &start_interface : start_interfaces) {
      if (start_interface == info_.joints.at(0).name + "/motion_p" ||
          start_interface == info_.joints.at(0).name + "/motion_v" ||
          start_interface == info_.joints.at(0).name + "/motion_kp" ||
          start_interface == info_.joints.at(0).name + "/motion_kd" ||
          start_interface == info_.joints.at(0).name + "/motion_tff") {
        ++motion_start_count;
      }
    }

    for (auto const& start_interface: start_interfaces) {
      if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        position_interface_running_.store(true);
        RCLCPP_INFO(getLogger(), "Starting position interface...");
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        velocity_interface_running_.store(true);
        RCLCPP_INFO(getLogger(), "Starting velocity interface...");
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        effort_interface_running_.store(true);
        RCLCPP_INFO(getLogger(), "Starting effort interface...");
        // Host-torque (effort) puts the whole control loop on the host: on a host
        // stall the motor holds its last commanded current unless the motor's own
        // 0xB3 comm-interruption protection (timeout_) is armed to autonomously
        // drop current (ADR 0008 comm-timeout backstop). Warn loudly if it is
        // disabled so running host-torque without the hardware backstop is never
        // silent. Set a nonzero `timeout` hardware param (recommended >= 200 ms;
        // see the halo_1 bring-up README) to arm it.
        if (timeout_ == std::chrono::milliseconds(0)) {
          RCLCPP_WARN(getLogger(),
            "Motor %u: effort (host-torque) interface started but the 0xB3 CAN "
            "comm-timeout backstop is DISABLED (timeout=0). A host stall will hold "
            "the last commanded current. Set a nonzero `timeout` hardware param "
            "(recommended >= 200 ms) before enabling host-torque on hardware.",
            actuator_id_);
        }
      }
    }

    if (motion_start_count == 5) {
      motion_interface_running_.store(true);
      RCLCPP_INFO(getLogger(), "Starting motion interfaces...");
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::read(rclcpp::Time const& /*time*/,
    rclcpp::Duration const& /*period*/) {
    motor_state_ = async_motor_state_.load();
    if (motor_first_reading_valid_.load()) {
      position_state_ = async_position_state_.load();
      velocity_state_ = async_velocity_state_.load();
      effort_state_ = async_effort_state_.load();
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::write(rclcpp::Time const& /*time*/,
    rclcpp::Duration const& /*period*/) {
    // TODO: Make sure that all commands are finite
    if (position_interface_running_) {
      async_position_command_.store(position_command_);
    } else if (velocity_interface_running_) {
      async_velocity_command_.store(velocity_command_);
    } else if (effort_interface_running_) {
      async_effort_command_.store(effort_command_);
    } else if (motion_interface_running_) {
      async_motion_p_command_.store(motion_p_command_);
      async_motion_v_command_.store(motion_v_command_);
      async_motion_kp_command_.store(motion_kp_command_);
      async_motion_kd_command_.store(motion_kd_command_);
      async_motion_tff_command_.store(motion_tff_command_);
    }
    return hardware_interface::return_type::OK;
  }

  rclcpp::Logger MyActuatorRmdHardwareInterface::getLogger() {
    return rclcpp::get_logger("MyActuatorRmdHardwareInterface");
  }

  void MyActuatorRmdHardwareInterface::asyncThread(std::chrono::milliseconds const& cycle_time) {
    // Drain any straggler reply left in driver_'s receive buffer. Both the
    // pipelined host-torque loop (0xA1 + 0x92) and the startup/offline probe +
    // settle sequence (0xB5 -> 0xB3 -> 0x92) share the single driver_ socket:
    // a late reply arriving after a recv timeout would otherwise linger and shift
    // subsequent sendRecv replies off by one (e.g. a permanent 0xB5 <-> 0xB3
    // ProtocolException livelock during offline probing). Only driver_ is
    // drained; the motion branch's 0x500 reply lives on motion_driver_.
    auto flush_rx_buffer = [this]() {
      if (actuator_interface_) {
        try {
          actuator_interface_->flushReceiveBuffer();
        } catch (const std::exception& flush_e) {
          RCLCPP_WARN(getLogger(), "Motor %u receive-buffer flush failed: %s", actuator_id_, flush_e.what());
        } catch (...) {
          RCLCPP_WARN(getLogger(), "Motor %u receive-buffer flush failed (unknown exception)", actuator_id_);
        }
      }
    };

    if (motor_online_.load()) {
      try {
        actuator_interface_->setTimeout(timeout_);
      } catch (const std::exception& e) {
        RCLCPP_WARN(getLogger(), "Motor %u failed to set timeout: %s", actuator_id_, e.what());
        flush_rx_buffer();
        motor_online_.store(false);
        motor_first_reading_valid_.store(false);
        telemetry_snapshot_.online = false;
        telemetry_snapshot_.status1_valid = false;
        telemetry_snapshot_.feedback_temp_valid = false;
        telemetry_buffer_.write(telemetry_snapshot_);
      }
    }

    constexpr int MAX_CONSECUTIVE_ERRORS = 5;
    constexpr int MAX_CONSECUTIVE_STATUS1_ERRORS = 3;
    constexpr std::chrono::microseconds kDefaultCanRecvTimeout {std::chrono::seconds(1)};
    // Bound wait on an optional 0x9A reply well below the 200 ms 0xB3 comm-timeout
    // backstop (5 ms is ~3.5x the ~1.4 ms hardware CAN RTT).
    constexpr std::chrono::microseconds kStatus1RecvTimeout {std::chrono::milliseconds(5)};
    int consecutive_errors = 0;
    int consecutive_status1_errors = 0;
    bool first_error_logged = false;
    int offline_tick_counter = 0;
    int const probe_interval_ticks = std::max(1, static_cast<int>(500 / cycle_time.count()));

    struct ScopedRecvTimeout {
      TimedCanDriver& drv;
      std::chrono::microseconds restore;
      bool active {false};
      ScopedRecvTimeout(
        TimedCanDriver& d,
        std::chrono::microseconds const bound,
        std::chrono::microseconds const restore_timeout) noexcept
      : drv{d}, restore{restore_timeout} {
        try {
          drv.setRecvTimeout(bound);
          active = true;
        } catch (...) {
        }
      }
      ~ScopedRecvTimeout() noexcept {
        if (active) {
          try {
            drv.setRecvTimeout(restore);
          } catch (...) {
          }
        }
      }
    };

    // Low-rate 0x9A (MotorStatus1) polling cadence, staggered by actuator_id_
    // parity so azimuth (id=1) and elevation (id=2) are 500 ms apart on CAN.
    auto staggered_status1_start = [this](int const interval) noexcept -> int {
      if (interval <= 0) {
        return 0;
      }
      int const half {interval / 2};
      return ((actuator_id_ % 2U) == 1U)
        ? (interval - 1)
        : ((half > 0) ? (half - 1) : 0);
    };
    int last_status1_interval {status1_interval_ticks_.load(std::memory_order_relaxed)};
    int status1_tick_counter {staggered_status1_start(last_status1_interval)};

    auto record_status1_error = [this, &consecutive_status1_errors]() noexcept {
      ++telemetry_snapshot_.status1_errors;
      ++consecutive_status1_errors;
      if (consecutive_status1_errors >= MAX_CONSECUTIVE_STATUS1_ERRORS) {
        telemetry_snapshot_.status1_valid = false;
      }
    };

    auto apply_status1 = [this, &consecutive_status1_errors, &record_status1_error](
      myactuator_rmd::MotorStatus1 const& status1) noexcept {
      if (std::isfinite(status1.voltage)) {
        consecutive_status1_errors = 0;
        telemetry_snapshot_.status1_valid = true;
        telemetry_snapshot_.status1_temperature_c = static_cast<std::int32_t>(status1.temperature);
        telemetry_snapshot_.bus_voltage_v = status1.voltage;
        telemetry_snapshot_.brake_released = status1.is_brake_released;
        telemetry_snapshot_.error_code = static_cast<std::uint16_t>(status1.error_code);
        ++telemetry_snapshot_.status1_seq;
      } else {
        record_status1_error();
      }
    };

    // Liveness / trust bookkeeping (async thread only).
    bool ever_trusted = false;            // a position has been trusted at least once
    auto online_since {std::chrono::steady_clock::now()};  // when the motor (re)started answering
    bool have_settle_sample = false;
    double settle_prev_deg = 0.0;
    // Hold latch: after a position is (re)trusted, the command buffers may still
    // hold whatever was there before (a pre-dropout target with non-zero gains,
    // or the boot-time zeros). Until the controller delivers a command that
    // differs from that snapshot, only a no-motion command is sent.
    bool hold_until_fresh = false;
    // Canonical position (rad) captured at the trust edge: what the hold
    // commands. Not async_position_state_, which in position mode is refreshed
    // from the 0xA4 reply's whole-degree shaft_angle and would step the hold.
    double trusted_position = 0.0;
    struct CommandSnapshot {
      double position, velocity, effort, mp, mv, mkp, mkd, mtff;
    } stale {};
    auto snapshot_commands = [this]() {
      return CommandSnapshot{
        async_position_command_.load(), async_velocity_command_.load(), async_effort_command_.load(),
        async_motion_p_command_.load(), async_motion_v_command_.load(), async_motion_kp_command_.load(),
        async_motion_kd_command_.load(), async_motion_tff_command_.load()};
    };

    auto go_offline = [this, &offline_tick_counter, &ever_trusted, &have_settle_sample,
                       &consecutive_status1_errors, &flush_rx_buffer]() {
      flush_rx_buffer();
      motor_online_.store(false);
      motor_first_reading_valid_.store(false);
      double const new_state {ever_trusted ? kMotorStateDropped : kMotorStateNeverOnline};
      async_motor_state_.store(new_state);
      telemetry_snapshot_.online = false;
      telemetry_snapshot_.motor_state = new_state;
      telemetry_snapshot_.status1_valid = false;
      telemetry_snapshot_.feedback_temp_valid = false;
      telemetry_buffer_.write(telemetry_snapshot_);
      consecutive_status1_errors = 0;
      have_settle_sample = false;
      offline_tick_counter = 0;
    };

    auto handle_error = [this, &consecutive_errors, &first_error_logged, &go_offline, &flush_rx_buffer](
      const std::exception& e) {
      consecutive_errors++;
      if (!first_error_logged) {
        RCLCPP_WARN(getLogger(), "Motor %u CAN error: %s", actuator_id_, e.what());
        first_error_logged = true;
      }
      if (consecutive_errors >= MAX_CONSECUTIVE_ERRORS) {
        RCLCPP_ERROR(getLogger(), "Motor %u went offline after %d consecutive errors",
          actuator_id_, MAX_CONSECUTIVE_ERRORS);
        go_offline();
      } else {
        flush_rx_buffer();
      }
    };

    // Raw encoder position publisher. position_rad is the unsigned, motor-frame
    // multi-turn angle exactly as received and fed into the velocity estimator,
    // stamped at receive time so the velocity-estimate filter can be tuned or
    // replayed offline against the true sample timing. Pre-allocate the message
    // once outside the loop and skip publishing when no subscriber is attached
    // so the 500 Hz SCHED_FIFO loop performs zero per-tick vector allocations.
    sensor_msgs::msg::JointState raw_encoder_msg;
    raw_encoder_msg.name = {info_.joints.empty() ? std::string{} : info_.joints.at(0).name};
    raw_encoder_msg.position.resize(1, 0.0);
    auto publish_raw_encoder = [this, &raw_encoder_msg](double const position_rad) {
      if (!raw_encoder_pub_ || !param_node_ ||
          (raw_encoder_pub_->get_subscription_count() == 0 &&
           raw_encoder_pub_->get_intra_process_subscription_count() == 0)) {
        return;
      }
      raw_encoder_msg.header.stamp = param_node_->now();
      raw_encoder_msg.position[0] = position_rad;
      raw_encoder_pub_->publish(raw_encoder_msg);
    };

#ifdef MYACTUATOR_RMD_HARDWARE__ASYNC_LOOP_STATS
    std::uint64_t loop_count {0};
    std::uint64_t overrun_count {0};
    double total_io_us {0.0};
    double max_io_us {0.0};
    auto stats_start = std::chrono::steady_clock::now();
    const auto stats_interval = std::chrono::seconds(5);
#endif

    auto wakeup_time {std::chrono::steady_clock::now()};
    // Resync wakeup_time after any overrun (e.g. CAN timeout or dropped 0x9A)
    // so recovery never emits a zero-sleep burst of back-to-back CAN frames.
    auto sleep_next_cycle = [&wakeup_time]() {
      auto const post_io {std::chrono::steady_clock::now()};
      if (wakeup_time < post_io) {
        wakeup_time = post_io;
      }
      std::this_thread::sleep_until(wakeup_time);
    };

    while (!stop_async_thread_) {
      auto const now {std::chrono::steady_clock::now()};
      wakeup_time += cycle_time;

      // --- OFFLINE: probe periodically ---
      if (!motor_online_.load()) {
        offline_tick_counter++;
        if (offline_tick_counter >= probe_interval_ticks) {
          offline_tick_counter = 0;
          flush_rx_buffer();
          try {
            std::string const motor_model {actuator_interface_->getMotorModel()};
            actuator_interface_->setTimeout(timeout_);
            telemetry_snapshot_.model_valid = copy_trimmed_ascii(
              telemetry_snapshot_.motor_model, motor_model.data(), motor_model.size());
            // Query firmware version date (0xB2) on reconnect; failure must not
            // block the motor from coming online.
            try {
              std::uint32_t const ver {actuator_interface_->getVersionDate()};
              telemetry_snapshot_.version_date = ver;
              telemetry_snapshot_.version_valid = (ver != 0U);
            } catch (const std::exception& ver_e) {
              RCLCPP_WARN(getLogger(),
                "Motor %u failed to read firmware version date (0xB2) on reconnect (%s)",
                actuator_id_, ver_e.what());
              telemetry_snapshot_.version_date = 0U;
              telemetry_snapshot_.version_valid = false;
              flush_rx_buffer();
            }
            telemetry_snapshot_.online = true;
            telemetry_snapshot_.status1_valid = false;
            telemetry_snapshot_.feedback_temp_valid = false;
            telemetry_buffer_.write(telemetry_snapshot_);

            motor_online_.store(true);
            motor_first_reading_valid_.store(false);
            online_since = std::chrono::steady_clock::now();
            have_settle_sample = false;
            consecutive_errors = 0;
            consecutive_status1_errors = 0;
            first_error_logged = false;
            RCLCPP_INFO(getLogger(), "Motor %u is answering; waiting %ld ms for the encoder to settle "
              "before trusting its position", actuator_id_, static_cast<long>(ENCODER_SETTLE_TIME.count()));
          } catch (...) {
            // Still offline
          }
        }
        sleep_next_cycle();
        continue;
      }

      // --- SETTLE + FIRST TRUSTED READING: read only, never command ---
      // The multi-turn register is the source: getMotorStatus2().shaft_angle is
      // whole degrees and was the field that reported the power-up 0.0.
      if (!motor_first_reading_valid_.load()) {
        try {
          int const settle_cpr {encoder_counts_per_rev_.load(std::memory_order_relaxed)};
          double const angle_deg {
            (settle_cpr > 0) ?
            (static_cast<double>(actuator_interface_->getMultiTurnEncoderPosition()) *
              (360.0 / static_cast<double>(settle_cpr))) :
            static_cast<double>(actuator_interface_->getMultiTurnAngle())};
          bool const settled_by_time {std::chrono::steady_clock::now() - online_since >= ENCODER_SETTLE_TIME};
          bool const agrees {have_settle_sample &&
            std::abs(angle_deg - settle_prev_deg) <= ENCODER_SETTLE_TOLERANCE_DEG};
          settle_prev_deg = angle_deg;
          have_settle_sample = true;
          if (settled_by_time && agrees && std::isfinite(angle_deg)) {
            double const position_rad {degToRad(angle_deg)};
            async_position_state_.store(direction_sign_ * position_rad);
            async_velocity_state_.store(0.0);
            async_effort_state_.store(0.0);
            // Prime the velocity estimator so the first normal cycle does not see a
            // jump from a stale pre-dropout position.
            (void)velocity_estimator_->update(position_rad);
            (void)velocity_estimator_->update(position_rad);
            trusted_position = direction_sign_ * position_rad;
            stale = snapshot_commands();
            hold_until_fresh = true;
            motor_first_reading_valid_.store(true);
            async_motor_state_.store(kMotorStateOnline);
            telemetry_snapshot_.online = true;
            telemetry_snapshot_.motor_state = kMotorStateOnline;
            telemetry_buffer_.write(telemetry_snapshot_);
            last_status1_interval = status1_interval_ticks_.load(std::memory_order_relaxed);
            status1_tick_counter = staggered_status1_start(last_status1_interval);
            consecutive_status1_errors = 0;
            RCLCPP_INFO(getLogger(), "Motor %u position trusted (%.2f deg)%s; holding until a fresh command arrives",
              actuator_id_, angle_deg, ever_trusted ? " after reconnect" : "");
            ever_trusted = true;
          }
        } catch (const std::exception& e) {
          RCLCPP_WARN(getLogger(), "Motor %u reading during settle failed: %s", actuator_id_, e.what());
          go_offline();
        }
        sleep_next_cycle();
        continue;
      }

      // Release the hold latch once the controller has written a command that
      // differs from the snapshot taken when the position was trusted.
      if (hold_until_fresh) {
        auto const now_cmd = snapshot_commands();
        auto differs = [](double a, double b) { return std::isfinite(a) && a != b; };
        bool fresh {false};
        if (motion_interface_running_) {
          fresh = differs(now_cmd.mp, stale.mp) || differs(now_cmd.mv, stale.mv) ||
                  differs(now_cmd.mkp, stale.mkp) || differs(now_cmd.mkd, stale.mkd) ||
                  differs(now_cmd.mtff, stale.mtff);
        } else if (position_interface_running_) {
          fresh = differs(now_cmd.position, stale.position);
        } else if (velocity_interface_running_) {
          fresh = differs(now_cmd.velocity, stale.velocity);
        } else if (effort_interface_running_) {
          fresh = differs(now_cmd.effort, stale.effort);
        }
        // A buffered command that holds the measured position is safe to apply
        // even if it equals the snapshot bit for bit (a short outage on an
        // unmoved, balanced axis): it cannot slew. Without this the latch could
        // stay set forever, leaving the axis limp while core believes it holds.
        double const tol_rad {degToRad(ENCODER_SETTLE_TOLERANCE_DEG)};
        auto holds_here = [&](double cmd) {
          return std::isfinite(cmd) && std::abs(cmd - trusted_position) <= tol_rad;
        };
        if (!fresh && motion_interface_running_) {
          fresh = holds_here(now_cmd.mp) && std::isfinite(now_cmd.mv) && std::abs(now_cmd.mv) < 1e-6;
        } else if (!fresh && position_interface_running_) {
          fresh = holds_here(now_cmd.position);
        }
        if (fresh) {
          hold_until_fresh = false;
          RCLCPP_INFO(getLogger(), "Motor %u: fresh command received, hold released", actuator_id_);
        }
      }

      // --- NORMAL OPERATION ---
      int const status1_interval {status1_interval_ticks_.load(std::memory_order_relaxed)};
      if (status1_interval != last_status1_interval) {
        last_status1_interval = status1_interval;
        status1_tick_counter = staggered_status1_start(status1_interval);
        if (status1_interval == 0) {
          consecutive_status1_errors = 0;
          if (telemetry_snapshot_.status1_valid) {
            telemetry_snapshot_.status1_valid = false;
            telemetry_buffer_.write(telemetry_snapshot_);
          }
        }
      }
      bool status1_due {false};
      if (status1_interval > 0) {
        ++status1_tick_counter;
        if (status1_tick_counter >= status1_interval) {
          status1_tick_counter = 0;
          status1_due = true;
        }
      }

      try {
        // While the hold latch is set, every mode gets a no-motion command: the
        // measured (canonical) position, zero velocity/torque, zero gains.
        double const held_position {trusted_position};
        if (position_interface_running_) {
          double const cmd {hold_until_fresh ? held_position : async_position_command_.load()};
          feedback_ = actuator_interface_->sendPositionAbsoluteSetpoint(radToDeg(direction_sign_ * cmd), max_velocity_);
        } else if (velocity_interface_running_) {
          double const cmd {hold_until_fresh ? 0.0 : async_velocity_command_.load()};
          feedback_ = actuator_interface_->sendVelocitySetpoint(radToDeg(direction_sign_ * cmd));
        } else if (effort_interface_running_) {
          // Pipelined host-torque: send the torque command (0xA1) and the fine
          // angle read (0x92) back-to-back (plus 0x9A at ~1 Hz when status1_due),
          // then collect replies dispatched by command byte. This overlaps round-trip
          // latencies, enabling 500 Hz operation with zero steady-state heap allocation.
          // Sign the canonical effort command into the motor frame (ADR 0006:
          // write = direction * canonical). The 0x92 angle is read back and
          // un-signed on state export (read = direction * raw), exactly as motion.
          // Honor the startup/reconnect hold latch: command 0.0 Nm until a fresh
          // controller command arrives after position trust is established.
          struct ScopedAllocGuard {
            void (*hook)(bool) noexcept;
            explicit ScopedAllocGuard(void (*h)(bool) noexcept) noexcept : hook{h} {
              if (hook != nullptr) {
                hook(true);
              }
            }
            ~ScopedAllocGuard() noexcept {
              if (hook != nullptr) {
                hook(false);
              }
            }
          };
          auto const alloc_hook = rt_alloc_guard_hook_.load(std::memory_order_relaxed);
          ScopedAllocGuard const alloc_guard {alloc_hook};

          double const effort_cmd {hold_until_fresh ? 0.0 : async_effort_command_.load()};
          int const cpr {encoder_counts_per_rev_.load(std::memory_order_relaxed)};
          double const cpr_d {(cpr > 0) ? static_cast<double>(cpr) : 131072.0};
          myactuator_rmd::TorqueAngleFeedback torque_angle {};
          actuator_interface_->sendTorqueSetpointAsync(
            static_cast<float>(direction_sign_ * effort_cmd),
            static_cast<float>(torque_constant_),
            static_cast<float>(max_current_));
          if (cpr > 0) {
            actuator_interface_->sendGetMultiTurnEncoderPosition();
          } else {
            actuator_interface_->sendGetMultiTurnAngle();
          }
          if (!status1_due) {
            torque_angle = actuator_interface_->recvTorqueAndAngle(cpr_d);
          } else {
            driver_->send(myactuator_rmd::GetMotorStatus1Request{}, actuator_id_);

            bool got_torque {false};
            bool got_angle {false};
            bool got_status1 {false};
            bool status1_err_counted {false};
            myactuator_rmd::MotorStatus1 status1 {};
            for (int i = 0; i < 3; ++i) {
              std::array<std::uint8_t, 8> raw {};
              bool const only_status1_remaining {got_torque && got_angle && !got_status1};
              try {
                if (only_status1_remaining) {
                  // Both essential control replies already arrived: bound wait on
                  // optional 0x9A to kStatus1RecvTimeout (5 ms) so a dropped 0x9A
                  // never stalls the loop for 1 s or trips the 0xB3 backstop.
                  ScopedRecvTimeout const bounded {*driver_, kStatus1RecvTimeout, kDefaultCanRecvTimeout};
                  raw = driver_->recv(actuator_id_);
                } else {
                  raw = driver_->recv(actuator_id_);
                }
              } catch (const std::exception&) {
                if (got_torque && got_angle) {
                  // Control replies already received; only 0x9A failed/timed out.
                  // Drain RX buffer and keep the 500 Hz control tick intact.
                  flush_rx_buffer();
                  record_status1_error();
                  status1_err_counted = true;
                  break;
                }
                throw;
              }
              switch (raw[0]) {
                case static_cast<std::uint8_t>(myactuator_rmd::CommandType::TORQUE_CLOSED_LOOP_CONTROL): {
                  myactuator_rmd::SetTorqueResponse const response {raw};
                  torque_angle.feedback = response.getStatus();
                  got_torque = true;
                  break;
                }
                case static_cast<std::uint8_t>(myactuator_rmd::CommandType::READ_MULTI_TURN_ANGLE): {
                  myactuator_rmd::GetMultiTurnAngleResponse const response {raw};
                  torque_angle.angle = response.getAngle();
                  torque_angle.angle_deg = static_cast<double>(torque_angle.angle);
                  got_angle = true;
                  break;
                }
                case static_cast<std::uint8_t>(myactuator_rmd::CommandType::READ_MULTI_TURN_ENCODER_POSITION): {
                  myactuator_rmd::GetMultiTurnEncoderPositionResponse const response {raw};
                  torque_angle.angle_deg = static_cast<double>(response.getPosition()) * (360.0 / cpr_d);
                  torque_angle.angle = static_cast<float>(torque_angle.angle_deg);
                  got_angle = true;
                  break;
                }
                case static_cast<std::uint8_t>(myactuator_rmd::CommandType::READ_MOTOR_STATUS_1_AND_ERROR_FLAG): {
                  myactuator_rmd::GetMotorStatus1Response const response {raw};
                  status1 = response.getStatus();
                  got_status1 = true;
                  break;
                }
                default: {
                  record_status1_error();
                  telemetry_buffer_.write(telemetry_snapshot_);
                  throw myactuator_rmd::ProtocolException(
                    "Unexpected command byte in pipelined host-torque+status1 reply");
                }
              }
            }
            if (!got_torque || !got_angle) {
              if (!status1_err_counted) {
                record_status1_error();
              }
              telemetry_buffer_.write(telemetry_snapshot_);
              throw myactuator_rmd::ProtocolException(
                "Incomplete pipelined host-torque+status1 reply");
            }
            if (got_status1) {
              apply_status1(status1);
            } else if (!status1_err_counted) {
              // e.g. duplicate control frame consumed the 3rd slot; drain any
              // late/queued 0x9A so it cannot poison the next cycle's recv.
              flush_rx_buffer();
              record_status1_error();
            }
            effort_status1_ticks_.fetch_add(1U, std::memory_order_relaxed);
          }

          auto const io_end {std::chrono::steady_clock::now()};
          auto const io_ns_signed = std::chrono::duration_cast<std::chrono::nanoseconds>(io_end - now).count();
          std::uint64_t const io_ns = (io_ns_signed > 0) ? static_cast<std::uint64_t>(io_ns_signed) : 0U;
          std::uint64_t const budget_ns = static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(cycle_time).count());
          effort_ticks_.fetch_add(1U, std::memory_order_relaxed);
          if (io_ns > budget_ns) {
            effort_overruns_.fetch_add(1U, std::memory_order_relaxed);
          }
          std::uint64_t prev_max = effort_max_io_ns_.load(std::memory_order_relaxed);
          while (io_ns > prev_max &&
                 !effort_max_io_ns_.compare_exchange_weak(prev_max, io_ns, std::memory_order_relaxed)) {
          }
#ifdef MYACTUATOR_RMD_HARDWARE__ASYNC_LOOP_STATS
          {
            double const io_us {static_cast<double>(io_ns) / 1000.0};
            total_io_us += io_us;
            if (io_us > max_io_us) max_io_us = io_us;
            ++loop_count;
            if (io_end > wakeup_time) ++overrun_count;
            if (io_end - stats_start >= stats_interval) {
              double const actual_rate = static_cast<double>(loop_count) /
                std::chrono::duration<double>(io_end - stats_start).count();
              RCLCPP_INFO(getLogger(),
                "Async loop [id=%u]: rate=%.1f Hz, io_mean=%.0f us, io_max=%.0f us, overruns=%lu/%lu (%.1f%%)",
                actuator_id_, actual_rate, total_io_us / loop_count, max_io_us,
                overrun_count, loop_count,
                100.0 * static_cast<double>(overrun_count) / loop_count);
              loop_count = 0;
              overrun_count = 0;
              total_io_us = 0.0;
              max_io_us = 0.0;
              stats_start = io_end;
            }
          }
#endif
          auto const position_rad = degToRad(torque_angle.angle_deg);
          async_position_state_.store(direction_sign_ * position_rad);
          // Effort state on the pipelined host-torque path is RAW current (the
          // effort_alpha / effort_low_pass_filter_ is intentionally NOT applied
          // here, matching the motion branch). See the effort_alpha note in the
          // hardware README.
          async_effort_state_.store(direction_sign_ * currentToTorque(torque_angle.feedback.current, torque_constant_));
          publish_raw_encoder(position_rad);
          auto const velocity_rad = velocity_estimator_->update(position_rad);
          async_velocity_state_.store(direction_sign_ * velocity_rad);
          feedback_.temperature = torque_angle.feedback.temperature;
          feedback_.shaft_angle = torque_angle.angle;
          feedback_.shaft_speed = radToDeg(velocity_rad);
          feedback_.current = torque_angle.feedback.current;
          telemetry_snapshot_.feedback_temperature_c = static_cast<std::int32_t>(torque_angle.feedback.temperature);
          telemetry_snapshot_.feedback_temp_valid = true;
          telemetry_buffer_.write(telemetry_snapshot_);
          consecutive_errors = 0;
          first_error_logged = false;
          sleep_next_cycle();
          continue;
        } else if (motion_interface_running_) {
          // Clamp kp/kd to [0, 4095] and cast to uint16_t
          auto clamp12 = [](double x) -> std::uint16_t {
            if (x < 0.0) return static_cast<std::uint16_t>(0);
            if (x > 4095.0) return static_cast<std::uint16_t>(4095);
            return static_cast<std::uint16_t>(x);
          };
          auto const p = hold_until_fresh ? held_position : async_motion_p_command_.load();
          auto const v = hold_until_fresh ? 0.0 : async_motion_v_command_.load();
          auto const kp = hold_until_fresh ? std::uint16_t{0} : clamp12(async_motion_kp_command_.load());
          auto const kd = hold_until_fresh ? std::uint16_t{0} : clamp12(async_motion_kd_command_.load());
          auto const tff = hold_until_fresh ? 0.0 : async_motion_tff_command_.load();
          // Interleaved send/recv: send commands first, then receive responses.
          // When status1_due, pipeline 0x9A on driver_ alongside 0x92 so there is
          // no extra sequential RTT.
          motion_actuator_interface_->sendMotionModeControl(
            static_cast<float>(direction_sign_ * p),
            static_cast<float>(direction_sign_ * v),
            kp, kd,
            static_cast<float>(direction_sign_ * tff));
          actuator_interface_->sendGetMultiTurnAngle();
          if (status1_due) {
            driver_->send(myactuator_rmd::GetMotorStatus1Request{}, actuator_id_);
          }
          auto response = motion_actuator_interface_->recvMotionModeControl();
          float position {0.0f};
          if (!status1_due) {
            position = actuator_interface_->recvGetMultiTurnAngle();
          } else {
            bool got_angle {false};
            bool got_status1 {false};
            bool status1_err_counted {false};
            myactuator_rmd::MotorStatus1 status1 {};
            for (int i = 0; i < 2; ++i) {
              std::array<std::uint8_t, 8> raw {};
              bool const only_status1_remaining {got_angle && !got_status1};
              try {
                if (only_status1_remaining) {
                  ScopedRecvTimeout const bounded {*driver_, kStatus1RecvTimeout, kDefaultCanRecvTimeout};
                  raw = driver_->recv(actuator_id_);
                } else {
                  raw = driver_->recv(actuator_id_);
                }
              } catch (const std::exception&) {
                if (got_angle) {
                  flush_rx_buffer();
                  record_status1_error();
                  status1_err_counted = true;
                  break;
                }
                throw;
              }
              if (raw[0] == static_cast<std::uint8_t>(myactuator_rmd::CommandType::READ_MULTI_TURN_ANGLE)) {
                myactuator_rmd::GetMultiTurnAngleResponse const resp {raw};
                position = resp.getAngle();
                got_angle = true;
              } else if (raw[0] == static_cast<std::uint8_t>(myactuator_rmd::CommandType::READ_MOTOR_STATUS_1_AND_ERROR_FLAG)) {
                myactuator_rmd::GetMotorStatus1Response const resp {raw};
                status1 = resp.getStatus();
                got_status1 = true;
              } else {
                record_status1_error();
                telemetry_buffer_.write(telemetry_snapshot_);
                throw myactuator_rmd::ProtocolException(
                  "Unexpected command byte in motion+status1 reply");
              }
            }
            if (!got_angle) {
              if (!status1_err_counted) {
                record_status1_error();
              }
              telemetry_buffer_.write(telemetry_snapshot_);
              throw myactuator_rmd::ProtocolException("Missing multi-turn angle in motion+status1 reply");
            }
            if (got_status1) {
              apply_status1(status1);
            } else if (!status1_err_counted) {
              flush_rx_buffer();
              record_status1_error();
            }
          }
#ifdef MYACTUATOR_RMD_HARDWARE__ASYNC_LOOP_STATS
          {
            auto const io_end {std::chrono::steady_clock::now()};
            double const io_us {std::chrono::duration<double, std::micro>(io_end - now).count()};
            total_io_us += io_us;
            if (io_us > max_io_us) max_io_us = io_us;
            ++loop_count;
            if (io_end > wakeup_time) ++overrun_count;
            if (io_end - stats_start >= stats_interval) {
              double const actual_rate = static_cast<double>(loop_count) /
                std::chrono::duration<double>(io_end - stats_start).count();
              RCLCPP_INFO(getLogger(),
                "Async loop [id=%u]: rate=%.1f Hz, io_mean=%.0f us, io_max=%.0f us, overruns=%lu/%lu (%.1f%%)",
                actuator_id_, actual_rate, total_io_us / loop_count, max_io_us,
                overrun_count, loop_count,
                100.0 * static_cast<double>(overrun_count) / loop_count);
              loop_count = 0;
              overrun_count = 0;
              total_io_us = 0.0;
              max_io_us = 0.0;
              stats_start = io_end;
            }
          }
#endif
          auto const position_rad = degToRad(position);
          async_position_state_.store(direction_sign_ * position_rad);
          async_effort_state_.store(direction_sign_ * response.getTorque());
          publish_raw_encoder(position_rad);
          auto const velocity_rad = velocity_estimator_->update(position_rad);
          async_velocity_state_.store(direction_sign_ * velocity_rad);
          // Publish raw motion debug data: [cmd_pos, cmd_vel, raw_pos, raw_vel, torque]
          if (motion_debug_pub_) {
            std_msgs::msg::Float64MultiArray msg;
            msg.data = {p, v, position_rad, static_cast<double>(response.getVelocity()),
                        static_cast<double>(response.getTorque())};
            motion_debug_pub_->publish(msg);
          }
          feedback_.shaft_angle = position;
          feedback_.shaft_speed = radToDeg(velocity_rad);
          feedback_.current = torqueToCurrent(response.getTorque(), torque_constant_);
          if (status1_due) {
            telemetry_buffer_.write(telemetry_snapshot_);
          }
          consecutive_errors = 0;
          first_error_logged = false;
          sleep_next_cycle();
          continue;
        } else {
          feedback_ = actuator_interface_->getMotorStatus2();
        }

        double const position_state {feedback_.shaft_angle};
        publish_raw_encoder(degToRad(position_state));
        double velocity_state {feedback_.shaft_speed};
        if (velocity_low_pass_filter_) {
          velocity_state = velocity_low_pass_filter_->apply(velocity_state);
        }
        double current_state {feedback_.current};
        if (effort_low_pass_filter_) {
          current_state = effort_low_pass_filter_->apply(current_state);
        }
        async_position_state_.store(direction_sign_ * degToRad(position_state));
        async_velocity_state_.store(direction_sign_ * degToRad(velocity_state));
        async_effort_state_.store(direction_sign_ * currentToTorque(current_state, torque_constant_));

        // Capture closed-loop/status2 temperature and optional 1 Hz 0x9A AFTER
        // control/state export. Isolate 0x9A failures so a transient status1
        // timeout never drops a healthy motor offline.
        telemetry_snapshot_.feedback_temperature_c = static_cast<std::int32_t>(feedback_.temperature);
        telemetry_snapshot_.feedback_temp_valid = true;
        if (status1_due) {
          try {
            ScopedRecvTimeout const bounded {*driver_, kStatus1RecvTimeout, kDefaultCanRecvTimeout};
            myactuator_rmd::MotorStatus1 const status1 {actuator_interface_->getMotorStatus1()};
            apply_status1(status1);
          } catch (const std::exception& s1_e) {
            flush_rx_buffer();
            record_status1_error();
            if (param_node_) {
              RCLCPP_WARN_THROTTLE(getLogger(), *param_node_->get_clock(), 5000,
                "Motor %u 0x9A status1 query failed: %s", actuator_id_, s1_e.what());
            }
          }
        }
        telemetry_buffer_.write(telemetry_snapshot_);

        consecutive_errors = 0;
        first_error_logged = false;
      } catch (const myactuator_rmd::can::Exception& e) {
        handle_error(e);
      } catch (const myactuator_rmd::Exception& e) {
        handle_error(e);
      } catch (const std::exception& e) {
        handle_error(e);
      }

      sleep_next_cycle();
    }
    // The 0xB3 backstop is deliberately NOT cleared here. Clearing it before
    // the stop command (as this used to) left a torque-mode motor with no
    // backstop if the stop then failed, and an unguarded throw here (silent
    // motor) terminated the process. stopActuatorSafely() sends the stop first
    // and clears the backstop after, with every call guarded.
    return;
  }

  bool MyActuatorRmdHardwareInterface::startAsyncThread(std::chrono::milliseconds const& cycle_time) {
    if (!async_thread_.joinable()) {
      async_thread_ = std::thread(&MyActuatorRmdHardwareInterface::asyncThread, this, cycle_time);
    } else {
      RCLCPP_WARN(getLogger(), "Could not start command thread, command thread already running!");
      return false;
    }

#ifdef MYACTUATOR_RMD_HARDWARE__THREAD_PRIORITY
    std::ifstream realtime_file {"/sys/kernel/realtime", std::ios::in};
    bool has_realtime {false};
    if (realtime_file.is_open()) {
      realtime_file >> has_realtime;
    }

    int policy {};
    struct ::sched_param param {};
    ::pthread_getschedparam(async_thread_.native_handle(), &policy, &param);
    if (has_realtime) {
      policy = SCHED_FIFO;
      RCLCPP_INFO(getLogger(), "Real-time system detected: Setting policy to 'SCHED_FIFO'...");
    }
    int const max_thread_priority {::sched_get_priority_max(policy)};
    if (max_thread_priority != -1) {
      param.sched_priority = max_thread_priority;
      if (::pthread_setschedparam(async_thread_.native_handle(), policy, &param) == 0) {
        RCLCPP_INFO(getLogger(), "Set thread priority '%d' and policy '%d' to async thread!",
          param.sched_priority, policy);
      } else {
        RCLCPP_WARN(getLogger(), "Failed to set thread priority '%d' and policy '%d' to async thread!",
          param.sched_priority, policy);
      }
    } else {
      RCLCPP_WARN(getLogger(), "Could not set thread priority to async thread: Failed to get max priority!");
    }
#endif  // MYACTUATOR_RMD_HARDWARE__THREAD_PRIORITY

    return true;
  }

  void MyActuatorRmdHardwareInterface::stopActuatorSafely(bool shutdown, char const* context) noexcept {
    if (!actuator_interface_) {
      return;
    }
    // 1. Stop first. A motor that does not answer leaves its last command
    //    running; there is nothing more the host can do over CAN, but it must
    //    not abort the process, so the remaining actuators still get theirs.
    bool stopped = false;
    try {
      if (shutdown) {
        actuator_interface_->shutdownMotor();
      } else {
        actuator_interface_->stopMotor();
      }
      stopped = true;
      RCLCPP_INFO(getLogger(), "Motor %u: %s sent (%s).", actuator_id_,
        shutdown ? "shutdown" : "stop", context);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(getLogger(), "Motor %u: %s FAILED in %s: %s. The motor may still be "
        "executing its last command.", actuator_id_, shutdown ? "shutdown" : "stop", context, e.what());
    } catch (...) {
      RCLCPP_ERROR(getLogger(), "Motor %u: %s FAILED in %s (unknown exception). The motor may "
        "still be executing its last command.", actuator_id_, shutdown ? "shutdown" : "stop", context);
    }
    // 2. Only after a successful stop, clear the 0xB3 comm-timeout backstop.
    //    If the stop failed, leave the backstop armed: in host-torque mode it is
    //    what drops the motor's current once the host goes quiet.
    if (!stopped || timeout_ == std::chrono::milliseconds(0)) {
      return;
    }
    try {
      actuator_interface_->setTimeout(std::chrono::milliseconds(0));
    } catch (const std::exception& e) {
      RCLCPP_WARN(getLogger(), "Motor %u: clearing the comm timeout failed in %s: %s",
        actuator_id_, context, e.what());
    } catch (...) {
      RCLCPP_WARN(getLogger(), "Motor %u: clearing the comm timeout failed in %s.", actuator_id_, context);
    }
  }

  void MyActuatorRmdHardwareInterface::publishDriveTelemetry() {
    if (!drive_telemetry_pub_) {
      return;
    }
    DriveTelemetrySnapshot snap {};
    if (!telemetry_buffer_.try_read(snap)) {
      return;
    }

    using diagnostic_msgs::msg::DiagnosticStatus;
    using diagnostic_msgs::msg::KeyValue;

    DiagnosticStatus msg {};
    msg.name = info_.joints.empty()
      ? ("motor_" + std::to_string(actuator_id_))
      : info_.joints.at(0).name;
    msg.hardware_id = snap.model_valid ? std::string{snap.motor_model} : std::string{};

    char const* motor_state_str = "UNKNOWN";
    if (snap.motor_state == kMotorStateOnline) {
      motor_state_str = "ONLINE";
    } else if (snap.motor_state == kMotorStateDropped) {
      motor_state_str = "DROPPED";
    } else if (snap.motor_state == kMotorStateNeverOnline) {
      motor_state_str = "NEVER_ONLINE";
    }

    if (snap.motor_state == kMotorStateDropped) {
      msg.level = DiagnosticStatus::ERROR;
      msg.message = snap.online ? "drive dropped (settling)" : "drive offline (dropped)";
    } else if (!snap.online) {
      msg.level = DiagnosticStatus::STALE;
      msg.message = "drive never online";
    } else if (snap.motor_state != kMotorStateOnline) {
      msg.level = DiagnosticStatus::WARN;
      msg.message = "drive settling";
    } else if (snap.status1_valid && snap.error_code != 0U) {
      msg.level = DiagnosticStatus::ERROR;
      msg.message = "drive error";
    } else if (!snap.status1_valid) {
      msg.level = DiagnosticStatus::WARN;
      msg.message = "status1 unavailable";
    } else {
      msg.level = DiagnosticStatus::OK;
      msg.message = "nominal";
    }

    auto push_kv = [&msg](std::string key, std::string value) {
      KeyValue kv {};
      kv.key = std::move(key);
      kv.value = std::move(value);
      msg.values.push_back(std::move(kv));
    };

    msg.values.reserve(14U);
    push_kv("motor_id", std::to_string(actuator_id_));
    push_kv("online", snap.online ? "true" : "false");
    push_kv("motor_state", motor_state_str);
    push_kv("motor_model", snap.model_valid ? std::string{snap.motor_model} : std::string{});
    push_kv("version_date", snap.version_valid ? std::to_string(snap.version_date) : std::string{});
    push_kv("status1_valid", snap.status1_valid ? "true" : "false");

    if (snap.status1_valid && std::isfinite(snap.bus_voltage_v)) {
      char buf[32] {};
      std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(snap.bus_voltage_v));
      push_kv("bus_voltage_v", buf);
    } else {
      push_kv("bus_voltage_v", "");
    }

    if (snap.status1_valid) {
      push_kv("motor_temperature_c", std::to_string(snap.status1_temperature_c));
    } else {
      push_kv("motor_temperature_c", "");
    }

    push_kv("feedback_temp_valid", snap.feedback_temp_valid ? "true" : "false");
    if (snap.feedback_temp_valid) {
      push_kv("feedback_temperature_c", std::to_string(snap.feedback_temperature_c));
    } else {
      push_kv("feedback_temperature_c", "");
    }

    if (snap.status1_valid) {
      push_kv("brake_released", snap.brake_released ? "true" : "false");
      char err_buf[16] {};
      std::snprintf(err_buf, sizeof(err_buf), "0x%04x", static_cast<unsigned>(snap.error_code));
      push_kv("error_code", err_buf);
    } else {
      push_kv("brake_released", "");
      push_kv("error_code", "");
    }

    push_kv("status1_seq", std::to_string(snap.status1_seq));
    push_kv("status1_errors", std::to_string(snap.status1_errors));

    drive_telemetry_pub_->publish(msg);
  }

  MyActuatorRmdHardwareInterface::EffortLoopStats
  MyActuatorRmdHardwareInterface::getEffortLoopStats() const noexcept {
    EffortLoopStats stats {};
    stats.ticks = effort_ticks_.load(std::memory_order_relaxed);
    stats.overruns = effort_overruns_.load(std::memory_order_relaxed);
    stats.max_io_ns = effort_max_io_ns_.load(std::memory_order_relaxed);
    stats.status1_ticks = effort_status1_ticks_.load(std::memory_order_relaxed);
    return stats;
  }

  void MyActuatorRmdHardwareInterface::setRtAllocGuardHook(void (*hook)(bool) noexcept) noexcept {
    rt_alloc_guard_hook_.store(hook, std::memory_order_relaxed);
  }

  bool MyActuatorRmdHardwareInterface::readDriveTelemetrySnapshot(
    DriveTelemetrySnapshot& out) const noexcept {
    return telemetry_buffer_.try_read(out);
  }

  void MyActuatorRmdHardwareInterface::stopAsyncThread() {
    if (async_thread_.joinable()) {
      stop_async_thread_.store(true);
      async_thread_.join();
    } else {
      RCLCPP_WARN(getLogger(), "Could not stop command thread: Not running!");
    }
    return;
  }

}  // namespace myactuator_rmd_hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(myactuator_rmd_hardware::MyActuatorRmdHardwareInterface, hardware_interface::ActuatorInterface)
