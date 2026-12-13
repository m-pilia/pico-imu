// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#include "src/imu/mpu6050.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace pico_imu {
namespace {

struct RegisterSetting {
    std::uint8_t reg;
    std::uint8_t value;
};

constexpr std::array REGISTER_SETTINGS{
    // SLEEP=0, CLKSEL=1 (PLL with X-gyro reference).
    RegisterSetting{.reg = Mpu6050::REG_PWR_MGMT_1, .value = 0x01},
    RegisterSetting{.reg = Mpu6050::REG_SMPLRT_DIV, .value = 0x00},
    // DLPF_CFG=1: 184 Hz accel / 188 Hz gyro bandwidth, 1 kHz gyro output rate.
    RegisterSetting{.reg = Mpu6050::REG_CONFIG, .value = 0x01},
    // FS_SEL=1: ±500 °/s.
    RegisterSetting{.reg = Mpu6050::REG_GYRO_CONFIG, .value = 0x08},
    // AFS_SEL=1: ±4 g.
    RegisterSetting{.reg = Mpu6050::REG_ACCEL_CONFIG, .value = 0x08},
    // Active high, push-pull, 50 µs pulse. A latched INT would stay high after a
    // missed sample, so no further rising edges would arrive.
    RegisterSetting{.reg = Mpu6050::REG_INT_PIN_CFG, .value = 0x00},
    // DATA_RDY_EN only.
    RegisterSetting{.reg = Mpu6050::REG_INT_ENABLE, .value = 0x01},
};

// Accel X/Y/Z, temperature, gyro X/Y/Z, each a big-endian int16.
constexpr std::size_t SAMPLE_SIZE{14};

// Integer ratios of the datasheet sensitivities: 8192 LSB/g, 65.5 LSB/(°/s),
// and 340 LSB/°C.
constexpr std::int32_t ACCEL_UG_NUM{15625};
constexpr std::int32_t ACCEL_UG_DEN{128};
constexpr std::int32_t GYRO_MDPS_NUM{2000};
constexpr std::int32_t GYRO_MDPS_DEN{131};
constexpr std::int32_t TEMPERATURE_CENTI_C_NUM{5};
constexpr std::int32_t TEMPERATURE_CENTI_C_DEN{17};
constexpr std::int32_t TEMPERATURE_CENTI_C_OFFSET{3653};

constexpr std::int32_t scale_rounded(std::int16_t raw, std::int32_t num, std::int32_t den) {
    const std::int32_t product{raw * num};
    const std::int32_t half{product < 0 ? -den / 2 : den / 2};
    return (product + half) / den;
}

constexpr std::int16_t big_endian_i16(std::span<const std::uint8_t, SAMPLE_SIZE> raw, std::size_t offset) {
    return static_cast<std::int16_t>((raw[offset] << 8) | raw[offset + 1]);
}

} // namespace

std::expected<void, Mpu6050Error> Mpu6050::initialize() {
    const std::array<std::uint8_t, 1> who_am_i_reg{REG_WHO_AM_I};
    std::array<std::uint8_t, 1> who_am_i{};
    if (!bus_.write_read(ADDRESS, who_am_i_reg, who_am_i)) {
        return std::unexpected{Mpu6050Error::Bus};
    }
    if (who_am_i[0] != WHO_AM_I_VALUE) {
        return std::unexpected{Mpu6050Error::WrongDevice};
    }

    for (const RegisterSetting& setting : REGISTER_SETTINGS) {
        const std::array<std::uint8_t, 2> write{setting.reg, setting.value};
        if (!bus_.write(ADDRESS, write)) {
            return std::unexpected{Mpu6050Error::Bus};
        }
    }
    return {};
}

std::expected<ImuSample, Mpu6050Error> Mpu6050::read_sample() {
    const std::array<std::uint8_t, 1> start_reg{REG_ACCEL_XOUT_H};
    std::array<std::uint8_t, SAMPLE_SIZE> raw{};
    if (!bus_.write_read(ADDRESS, start_reg, raw)) {
        return std::unexpected{Mpu6050Error::Bus};
    }

    ImuSample sample{};
    for (std::size_t axis{0}; axis < 3; ++axis) {
        sample.accel_ug[axis] = scale_rounded(big_endian_i16(raw, 2 * axis), ACCEL_UG_NUM, ACCEL_UG_DEN);
        sample.gyro_mdps[axis] = scale_rounded(big_endian_i16(raw, 8 + 2 * axis), GYRO_MDPS_NUM, GYRO_MDPS_DEN);
    }
    sample.temperature_centi_c =
        scale_rounded(big_endian_i16(raw, 6), TEMPERATURE_CENTI_C_NUM, TEMPERATURE_CENTI_C_DEN) +
        TEMPERATURE_CENTI_C_OFFSET;
    return sample;
}

} // namespace pico_imu
