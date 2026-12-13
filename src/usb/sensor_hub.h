// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#ifndef USB_SENSOR_HUB_H
#define USB_SENSOR_HUB_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "src/imu/mpu6050.h"
#include "src/usb/hid_sensor_descriptor.h"

namespace pico_imu {

// Payload excludes the report ID byte. It points into the hub and stays valid
// until the next call to next_report().
struct InputReport {
    std::uint8_t report_id;
    std::span<const std::uint8_t> payload;
};

// HID sensor state of the three sensors backed by one IMU. Feature and input
// report buffers exclude the leading report ID byte.
class SensorHub {
  public:
    SensorHub();

    // Returns the number of bytes written, or 0 for an unknown report ID or a
    // buffer too small for the report.
    [[nodiscard]] std::size_t get_feature(std::uint8_t report_id, std::span<std::uint8_t> buffer) const;

    // Rejects unknown report IDs and wrong lengths. Out-of-range selector
    // values select nothing, so they leave that state unchanged. Intervals below
    // the minimum are clamped to it.
    [[nodiscard]] bool set_feature(std::uint8_t report_id, std::span<const std::uint8_t> report);

    // Encodes the latest sample regardless of reporting and power state, for
    // host polling. Returns 0 if there is no sample or on the same errors as
    // get_feature().
    [[nodiscard]] std::size_t get_input(std::uint8_t report_id, std::span<std::uint8_t> buffer) const;

    void update(const ImuSample& sample, std::uint64_t timestamp_us);

    // Making the sensor unavailable also drops the latest sample, so nothing
    // stale is reported once it comes back.
    void set_sensor_available(bool available);

    // Returns at most one report: the first due sensor, in round-robin order
    // starting after the last one served.
    [[nodiscard]] std::optional<InputReport> next_report(std::uint64_t now_us);

  private:
    struct SensorState {
        bool reporting_on{false};
        bool power_on{false};
        std::uint32_t interval_ms;
        std::uint32_t minimum_interval_ms;
        std::optional<std::uint64_t> last_sent_us{};
    };

    bool is_due(const SensorState& sensor, std::uint64_t now_us) const;
    std::size_t encode_input(std::size_t sensor, std::span<std::uint8_t> buffer) const;

    std::array<SensorState, SENSOR_COUNT> sensors_;
    ImuSample sample_{};
    std::uint64_t timestamp_us_{0};
    bool has_sample_{false};
    bool available_{false};
    std::size_t next_sensor_{0};
    std::array<std::uint8_t, MAX_INPUT_REPORT_SIZE> report_buffer_{};
};

} // namespace pico_imu

#endif // USB_SENSOR_HUB_H
