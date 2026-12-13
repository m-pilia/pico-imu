// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#include "src/usb/sensor_hub.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace pico_imu {
namespace {

static_assert(std::endian::native == std::endian::little, "HID reports are little-endian");

constexpr std::uint32_t ACCEL_DEFAULT_INTERVAL_MS{10};
constexpr std::uint32_t ACCEL_MINIMUM_INTERVAL_MS{2};
constexpr std::uint32_t GYRO_DEFAULT_INTERVAL_MS{10};
constexpr std::uint32_t GYRO_MINIMUM_INTERVAL_MS{2};
constexpr std::uint32_t TEMPERATURE_DEFAULT_INTERVAL_MS{1000};
constexpr std::uint32_t TEMPERATURE_MINIMUM_INTERVAL_MS{100};

constexpr std::uint64_t US_PER_MS{1000};

std::optional<std::size_t> sensor_index(std::uint8_t report_id) {
    const auto it{std::ranges::find(REPORT_IDS, report_id)};
    if (it == REPORT_IDS.end()) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(it - REPORT_IDS.begin());
}

template <typename Report>
std::size_t serialize(const Report& report, std::span<std::uint8_t> buffer) {
    if (buffer.size() < sizeof(Report)) {
        return 0;
    }
    const auto bytes{std::bit_cast<std::array<std::uint8_t, sizeof(Report)>>(report)};
    std::ranges::copy(bytes, buffer.begin());
    return bytes.size();
}

// Both selectors span the same 1..6 range.
bool is_valid_selector(std::uint8_t selector) {
    static_assert(ReportingState::NoEvents == static_cast<ReportingState>(PowerState::Undefined));
    static_assert(ReportingState::ThresholdEventsWake == static_cast<ReportingState>(PowerState::D4PowerOff));
    return selector >= static_cast<std::uint8_t>(ReportingState::NoEvents) &&
           selector <= static_cast<std::uint8_t>(ReportingState::ThresholdEventsWake);
}

// Change sensitivity is not supported, so threshold reporting means all events.
bool reporting_enabled(ReportingState state) {
    return state != ReportingState::NoEvents && state != ReportingState::NoEventsWake;
}

bool power_enabled(PowerState state) { return state == PowerState::D0FullPower || state == PowerState::D1LowPower; }

} // namespace

SensorHub::SensorHub()
    : sensors_{{
          {.interval_ms = ACCEL_DEFAULT_INTERVAL_MS, .minimum_interval_ms = ACCEL_MINIMUM_INTERVAL_MS},
          {.interval_ms = GYRO_DEFAULT_INTERVAL_MS, .minimum_interval_ms = GYRO_MINIMUM_INTERVAL_MS},
          {.interval_ms = TEMPERATURE_DEFAULT_INTERVAL_MS, .minimum_interval_ms = TEMPERATURE_MINIMUM_INTERVAL_MS},
      }} {}

std::size_t SensorHub::get_feature(std::uint8_t report_id, std::span<std::uint8_t> buffer) const {
    const std::optional<std::size_t> index{sensor_index(report_id)};
    if (!index) {
        return 0;
    }
    const SensorState& sensor{sensors_[*index]};
    const FeatureReport report{
        .reporting_state =
            static_cast<std::uint8_t>(sensor.reporting_on ? ReportingState::AllEvents : ReportingState::NoEvents),
        .power_state = static_cast<std::uint8_t>(sensor.power_on ? PowerState::D0FullPower : PowerState::D4PowerOff),
        .report_interval_ms = sensor.interval_ms,
        .minimum_report_interval_ms = sensor.minimum_interval_ms,
    };
    return serialize(report, buffer);
}

bool SensorHub::set_feature(std::uint8_t report_id, std::span<const std::uint8_t> report) {
    const std::optional<std::size_t> index{sensor_index(report_id)};
    if (!index || report.size() != sizeof(FeatureReport)) {
        return false;
    }
    std::array<std::uint8_t, sizeof(FeatureReport)> bytes{};
    std::ranges::copy(report, bytes.begin());
    const auto feature{std::bit_cast<FeatureReport>(bytes)};

    SensorState& sensor{sensors_[*index]};
    if (is_valid_selector(feature.reporting_state)) {
        sensor.reporting_on = reporting_enabled(static_cast<ReportingState>(feature.reporting_state));
    }
    if (is_valid_selector(feature.power_state)) {
        sensor.power_on = power_enabled(static_cast<PowerState>(feature.power_state));
    }
    sensor.interval_ms = std::max(feature.report_interval_ms, sensor.minimum_interval_ms);
    return true;
}

std::size_t SensorHub::get_input(std::uint8_t report_id, std::span<std::uint8_t> buffer) const {
    const std::optional<std::size_t> index{sensor_index(report_id)};
    if (!index || !available_ || !has_sample_) {
        return 0;
    }
    return encode_input(*index, buffer);
}

void SensorHub::update(const ImuSample& sample, std::uint64_t timestamp_us) {
    sample_ = sample;
    timestamp_us_ = timestamp_us;
    has_sample_ = true;
}

void SensorHub::set_sensor_available(bool available) {
    available_ = available;
    if (!available) {
        has_sample_ = false;
    }
}

std::optional<InputReport> SensorHub::next_report(std::uint64_t now_us) {
    if (!available_ || !has_sample_) {
        return std::nullopt;
    }
    for (std::size_t offset{0}; offset < SENSOR_COUNT; ++offset) {
        const std::size_t index{(next_sensor_ + offset) % SENSOR_COUNT};
        SensorState& sensor{sensors_[index]};
        if (!is_due(sensor, now_us)) {
            continue;
        }
        sensor.last_sent_us = now_us;
        next_sensor_ = (index + 1) % SENSOR_COUNT;
        const std::size_t size{encode_input(index, report_buffer_)};
        return InputReport{.report_id = REPORT_IDS[index], .payload = std::span{report_buffer_}.first(size)};
    }
    return std::nullopt;
}

bool SensorHub::is_due(const SensorState& sensor, std::uint64_t now_us) const {
    if (!sensor.reporting_on || !sensor.power_on) {
        return false;
    }
    return !sensor.last_sent_us || now_us - *sensor.last_sent_us >= sensor.interval_ms * US_PER_MS;
}

std::size_t SensorHub::encode_input(std::size_t sensor, std::span<std::uint8_t> buffer) const {
    switch (static_cast<SensorId>(sensor)) {
        case SensorId::Accel:
            return serialize(
                Axis3InputReport{
                    .x = sample_.accel_ug[0],
                    .y = sample_.accel_ug[1],
                    .z = sample_.accel_ug[2],
                    .timestamp_us = timestamp_us_,
                },
                buffer);
        case SensorId::Gyro:
            return serialize(
                Axis3InputReport{
                    .x = sample_.gyro_mdps[0],
                    .y = sample_.gyro_mdps[1],
                    .z = sample_.gyro_mdps[2],
                    .timestamp_us = timestamp_us_,
                },
                buffer);
        case SensorId::Temperature:
            return serialize(
                TemperatureInputReport{
                    .temperature = sample_.temperature_centi_c,
                    .timestamp_us = timestamp_us_,
                },
                buffer);
    }
    return 0;
}

} // namespace pico_imu
