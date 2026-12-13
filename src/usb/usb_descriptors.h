// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#ifndef USB_USB_DESCRIPTORS_H
#define USB_USB_DESCRIPTORS_H

#include "src/usb/sensor_hub.h"

namespace pico_imu {

// The instance TinyUSB's HID callbacks forward to. Only touch it from the
// thread that runs tud_task().
SensorHub& sensor_hub();

} // namespace pico_imu

#endif // USB_USB_DESCRIPTORS_H
