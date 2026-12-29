#ifndef MYACTUATOR_RMD_HARDWARE__DRIVE_TELEMETRY_BUFFER
#define MYACTUATOR_RMD_HARDWARE__DRIVE_TELEMETRY_BUFFER
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

namespace myactuator_rmd_hardware {

  inline constexpr double kDefaultTelemetryRateHz = 1.0;
  inline constexpr double kMinTelemetryRateHz = 0.05;
  inline constexpr double kMaxTelemetryRateHz = 2.0;

  /**\struct DriveTelemetrySnapshot
   * \brief
   *    Fixed-size trivially-copyable POD snapshot handed off wait-free from the
   *    RT async CAN thread to the non-RT diagnostic publisher thread.
  */
  struct DriveTelemetrySnapshot {
    char motor_model[16] {};             // null-terminated trimmed ASCII from 0xB5
    std::uint32_t version_date {0U};     // from 0xB2, e.g. 20250516, 0 if unavailable
    bool model_valid {false};
    bool version_valid {false};
    bool online {false};
    double motor_state {0.0};            // kMotorStateNeverOnline / kMotorStateOnline / kMotorStateDropped
    bool feedback_temp_valid {false};
    std::int32_t feedback_temperature_c {0};
    bool status1_valid {false};
    std::int32_t status1_temperature_c {0};
    float bus_voltage_v {0.0f};
    bool brake_released {false};
    std::uint16_t error_code {0U};
    std::uint64_t status1_seq {0U};      // monotonic counter incremented on each valid 0x9A sample
    std::uint64_t status1_errors {0U};   // monotonic counter for failed/skipped 0x9A queries
  };

  static_assert(std::is_trivially_copyable_v<DriveTelemetrySnapshot>,
    "DriveTelemetrySnapshot must be trivially copyable for lock-free seqlock handoff");

  /**\fn copy_trimmed_ascii
   * \brief
   *    Trim leading/trailing ASCII whitespace and NUL bytes from a fixed byte
   *    slice and copy safely into a null-terminated char buffer without any
   *    heap allocation. Returns true if at least one non-empty byte was copied.
  */
  template <std::size_t N>
  inline bool copy_trimmed_ascii(char (&dst)[N], char const* src, std::size_t src_len) noexcept {
    static_assert(N > 1U, "Destination buffer must hold at least one character plus NUL");
    std::memset(dst, 0, N);
    if (src == nullptr || src_len == 0U) {
      return false;
    }
    auto is_trim = [](unsigned char c) noexcept -> bool {
      return c == '\0' || c == ' ' || c == '\t' || c == '\r' || c == '\n';
    };
    std::size_t start {0U};
    while (start < src_len && is_trim(static_cast<unsigned char>(src[start]))) {
      ++start;
    }
    std::size_t end {src_len};
    while (end > start && is_trim(static_cast<unsigned char>(src[end - 1U]))) {
      --end;
    }
    std::size_t const len {std::min(end - start, N - 1U)};
    if (len == 0U) {
      return false;
    }
    std::memcpy(dst, src + start, len);
    dst[len] = '\0';
    return true;
  }

  /**\fn compute_status1_interval_ticks
   * \brief
   *    Convert a requested 0x9A telemetry polling rate [Hz] and async cycle
   *    period [ms] into an integer tick interval. Returns 0 when disabled
   *    (non-finite or below kMinTelemetryRateHz) and clamps both the rate
   *    ceiling (kMaxTelemetryRateHz) and tick count (INT_MAX) so neither
   *    extreme rates nor tiny positive values can overflow or saturate CAN.
  */
  inline int compute_status1_interval_ticks(
    double const rate_hz, std::chrono::milliseconds const cycle_time) noexcept {
    if (!std::isfinite(rate_hz) || rate_hz < kMinTelemetryRateHz || cycle_time.count() <= 0) {
      return 0;
    }
    double const clamped_hz {std::min(rate_hz, kMaxTelemetryRateHz)};
    double const ticks {1000.0 / (clamped_hz * static_cast<double>(cycle_time.count()))};
    if (!std::isfinite(ticks) || ticks <= 0.0) {
      return 0;
    }
    double const max_int {static_cast<double>(std::numeric_limits<int>::max())};
    double const clamped_ticks {std::min(ticks, max_int)};
    return std::max(1, static_cast<int>(std::lround(clamped_ticks)));
  }

  /**\class DriveTelemetryBuffer
   * \brief
   *    Single-writer, wait-free, zero-allocation seqlock for handing off
   *    DriveTelemetrySnapshot from the RT async CAN thread to the non-RT ROS
   *    publisher thread. Uses relaxed atomic uint64_t word storage bracketed by
   *    acquire/release fences so concurrent reads/writes are completely free of
   *    C++ data races.
  */
  class DriveTelemetryBuffer {
    public:
      static constexpr std::size_t kWordCount =
        (sizeof(DriveTelemetrySnapshot) + sizeof(std::uint64_t) - 1U) / sizeof(std::uint64_t);

      static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
        "DriveTelemetryBuffer requires lock-free 64-bit atomics");

      DriveTelemetryBuffer() noexcept {
        for (auto& w : words_) {
          w.store(0U, std::memory_order_relaxed);
        }
      }

      DriveTelemetryBuffer(DriveTelemetryBuffer const&) = delete;
      DriveTelemetryBuffer& operator=(DriveTelemetryBuffer const&) = delete;

      /**\fn write
       * \brief
       *    Single-writer wait-free publish. Never locks, blocks, or allocates.
      */
      void write(DriveTelemetrySnapshot const& snapshot) noexcept {
        std::array<std::uint64_t, kWordCount> raw {};
        std::memcpy(raw.data(), &snapshot, sizeof(DriveTelemetrySnapshot));

        std::uint64_t const s {seq_.load(std::memory_order_relaxed)};
        seq_.store(s + 1U, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        for (std::size_t i = 0U; i < kWordCount; ++i) {
          words_[i].store(raw[i], std::memory_order_relaxed);
        }
        seq_.store(s + 2U, std::memory_order_release);
      }

      /**\fn try_read
       * \brief
       *    Non-blocking consistent read with bounded retry count. Returns true
       *    iff a tear-free snapshot was read.
      */
      [[nodiscard]]
      bool try_read(DriveTelemetrySnapshot& out, int const max_attempts = 8) const noexcept {
        std::array<std::uint64_t, kWordCount> raw {};
        for (int attempt = 0; attempt < max_attempts; ++attempt) {
          std::uint64_t const s1 {seq_.load(std::memory_order_acquire)};
          if ((s1 & 1U) != 0U) {
            continue;
          }
          for (std::size_t i = 0U; i < kWordCount; ++i) {
            raw[i] = words_[i].load(std::memory_order_relaxed);
          }
          std::atomic_thread_fence(std::memory_order_acquire);
          std::uint64_t const s2 {seq_.load(std::memory_order_relaxed)};
          if (s1 == s2) {
            std::memcpy(static_cast<void*>(&out), raw.data(), sizeof(DriveTelemetrySnapshot));
            return true;
          }
        }
        return false;
      }

    private:
      std::atomic<std::uint64_t> seq_ {0U};
      std::array<std::atomic<std::uint64_t>, kWordCount> words_ {};
  };

}  // namespace myactuator_rmd_hardware

#endif  // MYACTUATOR_RMD_HARDWARE__DRIVE_TELEMETRY_BUFFER
