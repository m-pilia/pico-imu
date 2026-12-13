// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <vector>

#include <gtest/gtest.h>

#include "src/imu/mpu6050.h"
#include "src/usb/hid_sensor_descriptor.h"
#include "src/usb/sensor_hub.h"

namespace pico_imu {
namespace {

constexpr std::uint64_t US_PER_MS{1000};

template <typename T>
T read_le(std::span<const std::uint8_t> bytes, std::size_t offset) {
    std::uint64_t value{0};
    for (std::size_t i{0}; i < sizeof(T); ++i) {
        value |= static_cast<std::uint64_t>(bytes[offset + i]) << (8 * i);
    }
    return static_cast<T>(value);
}

FeatureReport get_feature(const SensorHub& hub, std::uint8_t report_id) {
    std::array<std::uint8_t, sizeof(FeatureReport)> bytes{};
    EXPECT_EQ(hub.get_feature(report_id, bytes), bytes.size());
    return FeatureReport{
        .reporting_state = bytes[offsetof(FeatureReport, reporting_state)],
        .power_state = bytes[offsetof(FeatureReport, power_state)],
        .report_interval_ms = read_le<std::uint32_t>(bytes, offsetof(FeatureReport, report_interval_ms)),
        .minimum_report_interval_ms =
            read_le<std::uint32_t>(bytes, offsetof(FeatureReport, minimum_report_interval_ms)),
    };
}

bool set_feature(
    SensorHub& hub,
    std::uint8_t report_id,
    ReportingState reporting,
    PowerState power,
    std::uint32_t interval_ms) {
    std::array<std::uint8_t, sizeof(FeatureReport)> bytes{};
    bytes[offsetof(FeatureReport, reporting_state)] = static_cast<std::uint8_t>(reporting);
    bytes[offsetof(FeatureReport, power_state)] = static_cast<std::uint8_t>(power);
    for (std::size_t i{0}; i < sizeof(std::uint32_t); ++i) {
        bytes[offsetof(FeatureReport, report_interval_ms) + i] = static_cast<std::uint8_t>(interval_ms >> (8 * i));
    }
    return hub.set_feature(report_id, bytes);
}

void enable(SensorHub& hub, std::uint8_t report_id, std::uint32_t interval_ms) {
    ASSERT_TRUE(set_feature(hub, report_id, ReportingState::AllEvents, PowerState::D0FullPower, interval_ms));
}

ImuSample make_sample() {
    return ImuSample{
        .accel_ug = {1'000'000, -2'000'000, 3'000'000},
        .gyro_mdps = {-4000, 5000, -6000},
        .temperature_centi_c = 2512,
    };
}

// Polls once per millisecond, as the 1 ms interrupt endpoint would, and records
// when each report ID was sent.
std::map<std::uint8_t, std::vector<std::uint64_t>> poll(SensorHub& hub, std::uint64_t duration_ms) {
    std::map<std::uint8_t, std::vector<std::uint64_t>> sent_us;
    for (std::uint64_t ms{0}; ms < duration_ms; ++ms) {
        const std::uint64_t now_us{ms * US_PER_MS};
        hub.update(make_sample(), now_us);
        if (const std::optional<InputReport> report{hub.next_report(now_us)}) {
            sent_us[report->report_id].push_back(now_us);
        }
    }
    return sent_us;
}

class SensorHubTest : public ::testing::Test {
  protected:
    SensorHubTest() {
        hub_.set_sensor_available(true);
        hub_.update(make_sample(), 0);
    }

    SensorHub hub_;
};

TEST_F(SensorHubTest, DefaultIntervals) {
    EXPECT_EQ(get_feature(hub_, ACCEL_REPORT_ID).report_interval_ms, 10u);
    EXPECT_EQ(get_feature(hub_, GYRO_REPORT_ID).report_interval_ms, 10u);
    EXPECT_EQ(get_feature(hub_, TEMPERATURE_REPORT_ID).report_interval_ms, 1000u);
}

TEST_F(SensorHubTest, FeatureRoundTrip) {
    ASSERT_TRUE(set_feature(hub_, GYRO_REPORT_ID, ReportingState::AllEvents, PowerState::D0FullPower, 25));

    const FeatureReport feature{get_feature(hub_, GYRO_REPORT_ID)};

    EXPECT_EQ(feature.reporting_state, static_cast<std::uint8_t>(ReportingState::AllEvents));
    EXPECT_EQ(feature.power_state, static_cast<std::uint8_t>(PowerState::D0FullPower));
    EXPECT_EQ(feature.report_interval_ms, 25u);
}

TEST_F(SensorHubTest, IntervalBelowMinimumIsClamped) {
    ASSERT_TRUE(set_feature(hub_, ACCEL_REPORT_ID, ReportingState::AllEvents, PowerState::D0FullPower, 1));
    ASSERT_TRUE(set_feature(hub_, TEMPERATURE_REPORT_ID, ReportingState::AllEvents, PowerState::D0FullPower, 0));

    const FeatureReport accel{get_feature(hub_, ACCEL_REPORT_ID)};
    const FeatureReport temperature{get_feature(hub_, TEMPERATURE_REPORT_ID)};

    EXPECT_EQ(accel.report_interval_ms, 2u);
    EXPECT_EQ(accel.minimum_report_interval_ms, 2u);
    EXPECT_EQ(temperature.report_interval_ms, 100u);
    EXPECT_EQ(temperature.minimum_report_interval_ms, 100u);
}

TEST_F(SensorHubTest, RejectsInvalidReportIdOrLength) {
    std::array<std::uint8_t, sizeof(FeatureReport)> feature{};
    std::array<std::uint8_t, sizeof(FeatureReport) + 1> too_long{};
    std::array<std::uint8_t, sizeof(Axis3InputReport)> input{};

    EXPECT_EQ(hub_.get_feature(0, feature), 0u);
    EXPECT_EQ(hub_.get_feature(4, feature), 0u);
    EXPECT_EQ(hub_.get_feature(ACCEL_REPORT_ID, std::span{feature}.first(sizeof(FeatureReport) - 1)), 0u);
    EXPECT_FALSE(hub_.set_feature(4, feature));
    EXPECT_FALSE(hub_.set_feature(ACCEL_REPORT_ID, std::span{feature}.first(sizeof(FeatureReport) - 1)));
    EXPECT_FALSE(hub_.set_feature(ACCEL_REPORT_ID, too_long));
    EXPECT_EQ(hub_.get_input(4, input), 0u);
    EXPECT_EQ(hub_.get_input(ACCEL_REPORT_ID, std::span{input}.first(sizeof(Axis3InputReport) - 1)), 0u);
}

TEST_F(SensorHubTest, SensorWithReportingOrPowerOffNeverReports) {
    enable(hub_, ACCEL_REPORT_ID, 10);
    ASSERT_TRUE(set_feature(hub_, GYRO_REPORT_ID, ReportingState::NoEvents, PowerState::D0FullPower, 10));
    ASSERT_TRUE(set_feature(hub_, TEMPERATURE_REPORT_ID, ReportingState::AllEvents, PowerState::D4PowerOff, 100));

    const auto sent_us{poll(hub_, 1000)};

    EXPECT_FALSE(sent_us.contains(GYRO_REPORT_ID));
    EXPECT_FALSE(sent_us.contains(TEMPERATURE_REPORT_ID));
    EXPECT_TRUE(sent_us.contains(ACCEL_REPORT_ID));
}

TEST_F(SensorHubTest, SensorsAreOffByDefault) { EXPECT_FALSE(hub_.next_report(0).has_value()); }

TEST_F(SensorHubTest, ReportsNoMoreOftenThanInterval) {
    enable(hub_, ACCEL_REPORT_ID, 10);

    const std::vector<std::uint64_t> sent_us{poll(hub_, 1000)[ACCEL_REPORT_ID]};

    ASSERT_EQ(sent_us.size(), 100u);
    for (std::size_t i{1}; i < sent_us.size(); ++i) {
        EXPECT_GE(sent_us[i] - sent_us[i - 1], 10 * US_PER_MS);
    }
}

TEST_F(SensorHubTest, EveryDueSensorIsServed) {
    // Accel and gyro at their minimum intervals alone fill every frame.
    enable(hub_, ACCEL_REPORT_ID, 2);
    enable(hub_, GYRO_REPORT_ID, 2);
    enable(hub_, TEMPERATURE_REPORT_ID, 100);

    auto sent_us{poll(hub_, 1000)};

    EXPECT_GE(sent_us[ACCEL_REPORT_ID].size(), 450u);
    EXPECT_GE(sent_us[GYRO_REPORT_ID].size(), 450u);
    EXPECT_GE(sent_us[TEMPERATURE_REPORT_ID].size(), 9u);
}

TEST_F(SensorHubTest, NoReportsWhileSensorUnavailable) {
    enable(hub_, ACCEL_REPORT_ID, 10);
    hub_.set_sensor_available(false);
    std::array<std::uint8_t, sizeof(Axis3InputReport)> input{};

    hub_.update(make_sample(), 0);

    EXPECT_FALSE(hub_.next_report(0).has_value());
    EXPECT_EQ(hub_.get_input(ACCEL_REPORT_ID, input), 0u);
}

TEST_F(SensorHubTest, NoStaleReportAfterSensorRecovers) {
    enable(hub_, ACCEL_REPORT_ID, 10);
    hub_.set_sensor_available(false);

    hub_.set_sensor_available(true);

    EXPECT_FALSE(hub_.next_report(0).has_value());
    hub_.update(make_sample(), 0);
    EXPECT_TRUE(hub_.next_report(0).has_value());
}

TEST_F(SensorHubTest, InputReportsCarryLatestSampleAndTimestamp) {
    enable(hub_, ACCEL_REPORT_ID, 10);
    enable(hub_, GYRO_REPORT_ID, 10);
    enable(hub_, TEMPERATURE_REPORT_ID, 100);
    constexpr std::uint64_t TIMESTAMP_US{0x0123'4567'89AB'CDEF};
    const ImuSample sample{make_sample()};
    hub_.update(ImuSample{}, 1);
    hub_.update(sample, TIMESTAMP_US);

    std::map<std::uint8_t, std::vector<std::uint8_t>> payloads;
    for (std::size_t i{0}; i < SENSOR_COUNT; ++i) {
        const std::optional<InputReport> report{hub_.next_report(0)};
        ASSERT_TRUE(report.has_value());
        payloads[report->report_id].assign(report->payload.begin(), report->payload.end());
    }

    const std::vector<std::uint8_t>& accel{payloads[ACCEL_REPORT_ID]};
    ASSERT_EQ(accel.size(), sizeof(Axis3InputReport));
    EXPECT_EQ(read_le<std::int32_t>(accel, offsetof(Axis3InputReport, x)), sample.accel_ug[0]);
    EXPECT_EQ(read_le<std::int32_t>(accel, offsetof(Axis3InputReport, y)), sample.accel_ug[1]);
    EXPECT_EQ(read_le<std::int32_t>(accel, offsetof(Axis3InputReport, z)), sample.accel_ug[2]);
    EXPECT_EQ(read_le<std::uint64_t>(accel, offsetof(Axis3InputReport, timestamp_us)), TIMESTAMP_US);

    const std::vector<std::uint8_t>& gyro{payloads[GYRO_REPORT_ID]};
    ASSERT_EQ(gyro.size(), sizeof(Axis3InputReport));
    EXPECT_EQ(read_le<std::int32_t>(gyro, offsetof(Axis3InputReport, x)), sample.gyro_mdps[0]);
    EXPECT_EQ(read_le<std::int32_t>(gyro, offsetof(Axis3InputReport, y)), sample.gyro_mdps[1]);
    EXPECT_EQ(read_le<std::int32_t>(gyro, offsetof(Axis3InputReport, z)), sample.gyro_mdps[2]);
    EXPECT_EQ(read_le<std::uint64_t>(gyro, offsetof(Axis3InputReport, timestamp_us)), TIMESTAMP_US);

    const std::vector<std::uint8_t>& temperature{payloads[TEMPERATURE_REPORT_ID]};
    ASSERT_EQ(temperature.size(), sizeof(TemperatureInputReport));
    EXPECT_EQ(
        read_le<std::int32_t>(temperature, offsetof(TemperatureInputReport, temperature)), sample.temperature_centi_c);
    EXPECT_EQ(read_le<std::uint64_t>(temperature, offsetof(TemperatureInputReport, timestamp_us)), TIMESTAMP_US);
}

TEST_F(SensorHubTest, PolledInputMatchesInterruptReport) {
    enable(hub_, GYRO_REPORT_ID, 10);
    std::array<std::uint8_t, sizeof(Axis3InputReport)> polled{};

    const std::size_t polled_size{hub_.get_input(GYRO_REPORT_ID, polled)};
    const std::optional<InputReport> report{hub_.next_report(0)};

    ASSERT_TRUE(report.has_value());
    ASSERT_EQ(polled_size, report->payload.size());
    EXPECT_TRUE(std::ranges::equal(polled, report->payload));
}

} // namespace
} // namespace pico_imu
