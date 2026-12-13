// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#ifndef IMU_MPU6050_H
#define IMU_MPU6050_H

#include <array>
#include <cstdint>
#include <expected>

#include "src/imu/i2c_bus.h"

namespace pico_imu {

struct ImuSample {
    std::array<std::int32_t, 3> accel_ug{};
    std::array<std::int32_t, 3> gyro_mdps{};
    std::int32_t temperature_centi_c{0};
};

enum class Mpu6050Error : std::uint8_t {
    Bus,
    WrongDevice,
};

// Configured for ±4 g, ±500 °/s, 1 kHz sample rate with a 50 µs data-ready
// pulse on INT for every sample.
class Mpu6050 {
  public:
    // AD0 low.
    static constexpr std::uint8_t ADDRESS{0x68};

    static constexpr std::uint8_t REG_SMPLRT_DIV{0x19};
    static constexpr std::uint8_t REG_CONFIG{0x1A};
    static constexpr std::uint8_t REG_GYRO_CONFIG{0x1B};
    static constexpr std::uint8_t REG_ACCEL_CONFIG{0x1C};
    static constexpr std::uint8_t REG_INT_PIN_CFG{0x37};
    static constexpr std::uint8_t REG_INT_ENABLE{0x38};
    static constexpr std::uint8_t REG_ACCEL_XOUT_H{0x3B};
    static constexpr std::uint8_t REG_PWR_MGMT_1{0x6B};
    static constexpr std::uint8_t REG_WHO_AM_I{0x75};

    static constexpr std::uint8_t WHO_AM_I_VALUE{0x68};

    explicit Mpu6050(I2cBus& bus)
        : bus_{bus} {}

    // Does not reset the device: every register the driver relies on is
    // written explicitly, so re-initialising after a Pico reboot is enough.
    [[nodiscard]] std::expected<void, Mpu6050Error> initialize();

    [[nodiscard]] std::expected<ImuSample, Mpu6050Error> read_sample();

  private:
    I2cBus& bus_;
};

} // namespace pico_imu

#endif // IMU_MPU6050_H
