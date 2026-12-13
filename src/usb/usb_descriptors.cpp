// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#include "src/usb/usb_descriptors.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "pico/unique_id.h"
#include "tusb.h" // IWYU pragma: keep

#include "src/usb/hid_sensor_descriptor.h"
#include "src/usb/sensor_hub.h"

namespace pico_imu {
namespace {

// pid.codes test VID/PID.
constexpr std::uint16_t USB_VID{0x1209};
constexpr std::uint16_t USB_PID{0x0001};
constexpr std::uint16_t USB_BCD_DEVICE{0x0100};

constexpr std::uint8_t STRID_LANGID{0};
constexpr std::uint8_t STRID_MANUFACTURER{1};
constexpr std::uint8_t STRID_PRODUCT{2};
constexpr std::uint8_t STRID_SERIAL{3};

constexpr std::uint8_t ITF_NUM_HID{0};
constexpr std::uint8_t ITF_NUM_TOTAL{1};
constexpr std::uint8_t EPNUM_HID_IN{0x81};
constexpr std::uint8_t HID_POLL_INTERVAL_MS{1};
constexpr std::uint8_t MAX_POWER_MA{100};

constexpr std::uint16_t CONFIG_TOTAL_LEN{TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN};

static_assert(MAX_INPUT_REPORT_SIZE + 1 <= CFG_TUD_HID_EP_BUFSIZE);
static_assert(sizeof(FeatureReport) + 1 <= CFG_TUD_HID_EP_BUFSIZE);

constexpr tusb_desc_device_t DEVICE_DESCRIPTOR{
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    // Class defined at interface level.
    .bDeviceClass = 0x00,
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USB_VID,
    .idProduct = USB_PID,
    .bcdDevice = USB_BCD_DEVICE,
    .iManufacturer = STRID_MANUFACTURER,
    .iProduct = STRID_PRODUCT,
    .iSerialNumber = STRID_SERIAL,
    .bNumConfigurations = 1,
};

constexpr std::array CONFIGURATION_DESCRIPTOR{std::to_array<std::uint8_t>({
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0, MAX_POWER_MA),
    TUD_HID_DESCRIPTOR(
        ITF_NUM_HID,
        0,
        HID_ITF_PROTOCOL_NONE,
        HID_REPORT_DESCRIPTOR.size(),
        EPNUM_HID_IN,
        CFG_TUD_HID_EP_BUFSIZE,
        HID_POLL_INTERVAL_MS),
})};
static_assert(CONFIGURATION_DESCRIPTOR.size() == CONFIG_TOTAL_LEN);

// Indexed from STRID_MANUFACTURER; the serial number is built at runtime.
constexpr std::array<std::string_view, 2> DESCRIPTOR_STRINGS{
    "m-pilia",  // STRID_MANUFACTURER
    "pico-imu", // STRID_PRODUCT
};

std::array<std::uint16_t, 32 + 1> desc_str{};

std::size_t copy_ascii(std::string_view str) {
    const std::size_t chr_count{std::min(str.size(), desc_str.size() - 1)};
    for (std::size_t i{0}; i < chr_count; ++i) {
        desc_str[1 + i] = static_cast<std::uint16_t>(str[i]);
    }
    return chr_count;
}

// Builds string descriptor `index` into desc_str, or returns nullptr for an unknown
// index so TinyUSB stalls the request.
const std::uint16_t* string_descriptor(std::uint8_t index) {
    std::size_t chr_count{0};

    if (index == STRID_LANGID) {
        desc_str[1] = 0x0409; // English (United States)
        chr_count = 1;
    } else if (index == STRID_SERIAL) {
        std::array<char, 2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1> serial{};
        pico_get_unique_board_id_string(serial.data(), serial.size());
        chr_count = copy_ascii(serial.data());
    } else {
        const std::size_t string_index{static_cast<std::size_t>(index - STRID_MANUFACTURER)};
        if (string_index >= DESCRIPTOR_STRINGS.size()) {
            return nullptr;
        }
        chr_count = copy_ascii(DESCRIPTOR_STRINGS[string_index]);
    }

    // First 16-bit word: length in bytes (incl. header) and descriptor type.
    desc_str[0] = static_cast<std::uint16_t>((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return desc_str.data();
}

} // namespace

SensorHub& sensor_hub() {
    static SensorHub hub;
    return hub;
}

} // namespace pico_imu

extern "C" {

const std::uint8_t* tud_descriptor_device_cb(void) {
    return reinterpret_cast<const std::uint8_t*>(&pico_imu::DEVICE_DESCRIPTOR);
}

const std::uint8_t* tud_descriptor_configuration_cb(std::uint8_t index) {
    (void)index;
    return pico_imu::CONFIGURATION_DESCRIPTOR.data();
}

const std::uint16_t* tud_descriptor_string_cb(std::uint8_t index, std::uint16_t langid) {
    (void)langid;
    return pico_imu::string_descriptor(index);
}

const std::uint8_t* tud_hid_descriptor_report_cb(std::uint8_t instance) {
    (void)instance;
    return pico_imu::HID_REPORT_DESCRIPTOR.data();
}

// TinyUSB strips the report ID from both directions and prepends it to replies.
std::uint16_t tud_hid_get_report_cb(
    std::uint8_t instance,
    std::uint8_t report_id,
    hid_report_type_t report_type,
    std::uint8_t* buffer,
    std::uint16_t reqlen) {
    (void)instance;
    const std::span<std::uint8_t> out{buffer, reqlen};
    switch (report_type) {
        case HID_REPORT_TYPE_FEATURE:
            return static_cast<std::uint16_t>(pico_imu::sensor_hub().get_feature(report_id, out));
        case HID_REPORT_TYPE_INPUT:
            return static_cast<std::uint16_t>(pico_imu::sensor_hub().get_input(report_id, out));
        default:
            return 0;
    }
}

void tud_hid_set_report_cb(
    std::uint8_t instance,
    std::uint8_t report_id,
    hid_report_type_t report_type,
    const std::uint8_t* buffer,
    std::uint16_t bufsize) {
    (void)instance;
    if (report_type == HID_REPORT_TYPE_FEATURE) {
        (void)pico_imu::sensor_hub().set_feature(report_id, std::span{buffer, bufsize});
    }
}

} // extern "C"
