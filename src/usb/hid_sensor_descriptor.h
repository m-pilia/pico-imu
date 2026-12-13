// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia
//
// HID Sensor hub report descriptor for an accelerometer, a gyrometer and a
// thermometer, laid out so the Linux hid-sensor-hub / hid-sensor-* IIO drivers
// bind without quirks. Report IDs are shared between the feature and input
// report of each sensor.

#ifndef USB_HID_SENSOR_DESCRIPTOR_H
#define USB_HID_SENSOR_DESCRIPTOR_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>

namespace pico_imu {

enum class SensorId : std::uint8_t {
    Accel,
    Gyro,
    Temperature,
};

constexpr std::size_t SENSOR_COUNT{3};

constexpr std::uint8_t ACCEL_REPORT_ID{1};
constexpr std::uint8_t GYRO_REPORT_ID{2};
constexpr std::uint8_t TEMPERATURE_REPORT_ID{3};

constexpr std::array<std::uint8_t, SENSOR_COUNT> REPORT_IDS{ACCEL_REPORT_ID, GYRO_REPORT_ID, TEMPERATURE_REPORT_ID};

// N-ary selectors are sent as `logical minimum + index` into the usage list.
// Linux hard-codes a logical minimum of 1 for both properties, so the
// descriptor declares 1 as well.
enum class ReportingState : std::uint8_t {
    NoEvents = 1,
    AllEvents,
    ThresholdEvents,
    NoEventsWake,
    AllEventsWake,
    ThresholdEventsWake,
};

enum class PowerState : std::uint8_t {
    Undefined = 1,
    D0FullPower,
    D1LowPower,
    D2StandbyWithWake,
    D3SleepWithWake,
    D4PowerOff,
};

struct [[gnu::packed]] FeatureReport {
    std::uint8_t reporting_state;
    std::uint8_t power_state;
    std::uint32_t report_interval_ms;
    std::uint32_t minimum_report_interval_ms;
};
static_assert(sizeof(FeatureReport) == 10);

struct [[gnu::packed]] Axis3InputReport {
    std::int32_t x;
    std::int32_t y;
    std::int32_t z;
    std::uint64_t timestamp_us;
};
static_assert(sizeof(Axis3InputReport) == 20);

struct [[gnu::packed]] TemperatureInputReport {
    std::int32_t temperature;
    std::uint64_t timestamp_us;
};
static_assert(sizeof(TemperatureInputReport) == 12);

// Report sizes exclude the leading report ID byte, which TinyUSB handles.
constexpr std::size_t MAX_INPUT_REPORT_SIZE{sizeof(Axis3InputReport)};

namespace detail {

constexpr std::uint8_t USAGE_PAGE_SENSOR{0x20};

constexpr std::uint16_t USAGE_SENSOR_COLLECTION{0x0001};
constexpr std::uint16_t USAGE_ACCEL_3D{0x0073};
constexpr std::uint16_t USAGE_GYRO_3D{0x0076};
constexpr std::uint16_t USAGE_TEMPERATURE{0x0033};

constexpr std::uint16_t USAGE_REPORT_INTERVAL{0x030E};
constexpr std::uint16_t USAGE_MINIMUM_REPORT_INTERVAL{0x0304};
constexpr std::uint16_t USAGE_REPORTING_STATE{0x0316};
constexpr std::uint16_t USAGE_POWER_STATE{0x0319};
constexpr std::uint16_t USAGE_REPORTING_STATE_FIRST{0x0840};
constexpr std::uint16_t USAGE_POWER_STATE_FIRST{0x0850};
constexpr std::uint16_t SELECTOR_COUNT{6};

constexpr std::uint16_t USAGE_ACCEL_X{0x0453};
constexpr std::uint16_t USAGE_ACCEL_Y{0x0454};
constexpr std::uint16_t USAGE_ACCEL_Z{0x0455};
constexpr std::uint16_t USAGE_GYRO_X{0x0457};
constexpr std::uint16_t USAGE_GYRO_Y{0x0458};
constexpr std::uint16_t USAGE_GYRO_Z{0x0459};
constexpr std::uint16_t USAGE_ENVIRONMENTAL_TEMPERATURE{0x0434};
constexpr std::uint16_t USAGE_TIMESTAMP{0x0529};

constexpr std::uint8_t COLLECTION_PHYSICAL{0x00};
constexpr std::uint8_t COLLECTION_APPLICATION{0x01};
constexpr std::uint8_t COLLECTION_LOGICAL{0x02};

constexpr std::uint8_t DATA_ARRAY_ABSOLUTE{0x00};
constexpr std::uint8_t DATA_VARIABLE_ABSOLUTE{0x02};

// With unit "none", Linux applies each sensor type's default unit (g, °/s, °C,
// seconds) scaled by the unit exponent, so these give µg, m°/s, 0.01 °C and µs.
// The exponent is the 4-bit two's complement form.
constexpr std::uint8_t EXPONENT_MICRO{0x0A};
constexpr std::uint8_t EXPONENT_MILLI{0x0D};
constexpr std::uint8_t EXPONENT_CENTI{0x0E};

// Encodes short items. N = 0 only measures the size.
template <std::size_t N>
class DescriptorWriter {
  public:
    constexpr std::size_t size() const { return size_; }
    constexpr const std::array<std::uint8_t, N>& bytes() const { return bytes_; }

    constexpr void usage_page(std::uint8_t page) { item(0x04, page, 1); }
    constexpr void usage(std::uint16_t id) { item(0x08, id, id <= 0xFF ? 1 : 2); }
    constexpr void collection(std::uint8_t type) { item(0xA0, type, 1); }
    constexpr void end_collection() { item(0xC0, 0, 0); }
    constexpr void report_id(std::uint8_t id) { item(0x84, id, 1); }
    constexpr void logical_minimum(std::int32_t value) { signed_item(0x14, value); }
    constexpr void logical_maximum(std::int32_t value) { signed_item(0x24, value); }
    constexpr void report_size(std::uint8_t bits) { item(0x74, bits, 1); }
    constexpr void report_count(std::uint8_t count) { item(0x94, count, 1); }
    constexpr void unit_none() { item(0x64, 0, 1); }
    constexpr void unit_exponent(std::uint8_t nibble) { item(0x54, nibble, 1); }
    constexpr void feature(std::uint8_t flags) { item(0xB0, flags, 1); }
    constexpr void input(std::uint8_t flags) { item(0x80, flags, 1); }

  private:
    constexpr void signed_item(std::uint8_t tag, std::int32_t value) {
        const std::size_t length{value >= -128 && value <= 127 ? 1u : value >= -32768 && value <= 32767 ? 2u : 4u};
        item(tag, static_cast<std::uint32_t>(value), length);
    }

    constexpr void item(std::uint8_t tag, std::uint32_t value, std::size_t length) {
        const std::uint8_t size_code{static_cast<std::uint8_t>(length == 4 ? 3 : length)};
        put(static_cast<std::uint8_t>(tag | size_code));
        for (std::size_t i{0}; i < length; ++i) {
            put(static_cast<std::uint8_t>(value >> (8 * i)));
        }
    }

    constexpr void put(std::uint8_t byte) {
        if constexpr (N > 0) {
            bytes_[size_] = byte;
        }
        ++size_;
    }

    std::array<std::uint8_t, N> bytes_{};
    std::size_t size_{0};
};

template <std::size_t N>
constexpr void selector_property(DescriptorWriter<N>& w, std::uint16_t property, std::uint16_t first_selector) {
    w.usage(property);
    w.logical_minimum(1);
    w.logical_maximum(SELECTOR_COUNT);
    w.report_size(8);
    w.report_count(1);
    w.collection(COLLECTION_LOGICAL);
    for (std::uint16_t i{0}; i < SELECTOR_COUNT; ++i) {
        w.usage(static_cast<std::uint16_t>(first_selector + i));
    }
    w.feature(DATA_ARRAY_ABSOLUTE);
    w.end_collection();
}

// Field order must match FeatureReport.
template <std::size_t N>
constexpr void feature_fields(DescriptorWriter<N>& w) {
    w.unit_exponent(0);
    selector_property(w, USAGE_REPORTING_STATE, USAGE_REPORTING_STATE_FIRST);
    selector_property(w, USAGE_POWER_STATE, USAGE_POWER_STATE_FIRST);
    // Unit "none" makes Linux assume milliseconds.
    w.logical_minimum(0);
    w.logical_maximum(std::numeric_limits<std::int32_t>::max());
    w.report_size(32);
    w.report_count(1);
    w.usage(USAGE_REPORT_INTERVAL);
    w.feature(DATA_VARIABLE_ABSOLUTE);
    w.usage(USAGE_MINIMUM_REPORT_INTERVAL);
    w.feature(DATA_VARIABLE_ABSOLUTE);
}

// Each value is its own main item: Linux looks fields up by their first usage
// and hands each field to the driver separately.
template <std::size_t N>
constexpr void
int32_inputs(DescriptorWriter<N>& w, std::uint8_t exponent, std::initializer_list<std::uint16_t> usages) {
    w.logical_minimum(std::numeric_limits<std::int32_t>::min());
    w.logical_maximum(std::numeric_limits<std::int32_t>::max());
    w.report_size(32);
    w.report_count(1);
    w.unit_exponent(exponent);
    for (const std::uint16_t usage : usages) {
        w.usage(usage);
        w.input(DATA_VARIABLE_ABSOLUTE);
    }
}

template <std::size_t N>
constexpr void timestamp_input(DescriptorWriter<N>& w) {
    w.report_size(64);
    w.unit_exponent(EXPONENT_MICRO);
    w.usage(USAGE_TIMESTAMP);
    w.input(DATA_VARIABLE_ABSOLUTE);
}

template <std::size_t N>
constexpr void write_descriptor(DescriptorWriter<N>& w) {
    w.usage_page(USAGE_PAGE_SENSOR);
    w.unit_none();
    w.usage(USAGE_SENSOR_COLLECTION);
    w.collection(COLLECTION_APPLICATION);

    w.report_id(ACCEL_REPORT_ID);
    w.usage(USAGE_ACCEL_3D);
    w.collection(COLLECTION_PHYSICAL);
    feature_fields(w);
    int32_inputs(w, EXPONENT_MICRO, {USAGE_ACCEL_X, USAGE_ACCEL_Y, USAGE_ACCEL_Z});
    timestamp_input(w);
    w.end_collection();

    w.report_id(GYRO_REPORT_ID);
    w.usage(USAGE_GYRO_3D);
    w.collection(COLLECTION_PHYSICAL);
    feature_fields(w);
    int32_inputs(w, EXPONENT_MILLI, {USAGE_GYRO_X, USAGE_GYRO_Y, USAGE_GYRO_Z});
    timestamp_input(w);
    w.end_collection();

    w.report_id(TEMPERATURE_REPORT_ID);
    w.usage(USAGE_TEMPERATURE);
    w.collection(COLLECTION_PHYSICAL);
    feature_fields(w);
    int32_inputs(w, EXPONENT_CENTI, {USAGE_ENVIRONMENTAL_TEMPERATURE});
    timestamp_input(w);
    w.end_collection();

    w.end_collection();
}

constexpr std::size_t REPORT_DESCRIPTOR_SIZE{[] {
    DescriptorWriter<0> w;
    write_descriptor(w);
    return w.size();
}()};

} // namespace detail

constexpr std::array<std::uint8_t, detail::REPORT_DESCRIPTOR_SIZE> HID_REPORT_DESCRIPTOR{[] {
    detail::DescriptorWriter<detail::REPORT_DESCRIPTOR_SIZE> w;
    detail::write_descriptor(w);
    return w.bytes();
}()};

} // namespace pico_imu

#endif // USB_HID_SENSOR_DESCRIPTOR_H
