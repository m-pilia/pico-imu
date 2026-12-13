// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#include <cstdint>

#include <gtest/gtest.h>

#include "src/imu/mpu6050.h"
#include "src/imu/test/fake_i2c_bus.h"

namespace pico_imu {
namespace {

class Mpu6050Test : public ::testing::Test {
  protected:
    Mpu6050Test() {
        bus_.reg(Mpu6050::REG_WHO_AM_I) = Mpu6050::WHO_AM_I_VALUE;
        // Power-on reset value: asleep.
        bus_.reg(Mpu6050::REG_PWR_MGMT_1) = 0x40;
    }

    void set_raw(std::uint8_t reg, std::int16_t value) {
        const auto bits{static_cast<std::uint16_t>(value)};
        bus_.reg(reg) = static_cast<std::uint8_t>(bits >> 8);
        bus_.reg(reg + 1) = static_cast<std::uint8_t>(bits & 0xFF);
    }

    FakeI2cBus bus_{Mpu6050::ADDRESS};
    Mpu6050 imu_{bus_};
};

constexpr std::uint8_t ACCEL_X{0x3B};
constexpr std::uint8_t ACCEL_Y{0x3D};
constexpr std::uint8_t ACCEL_Z{0x3F};
constexpr std::uint8_t TEMPERATURE{0x41};
constexpr std::uint8_t GYRO_X{0x43};
constexpr std::uint8_t GYRO_Y{0x45};
constexpr std::uint8_t GYRO_Z{0x47};

TEST_F(Mpu6050Test, InitializeConfiguresDevice) {
    ASSERT_TRUE(imu_.initialize().has_value());

    EXPECT_EQ(bus_.reg(Mpu6050::REG_PWR_MGMT_1) & 0x40, 0) << "device left asleep";
    EXPECT_EQ(bus_.reg(Mpu6050::REG_PWR_MGMT_1) & 0x07, 1) << "clock not PLL with X-gyro reference";
    EXPECT_EQ(bus_.reg(Mpu6050::REG_SMPLRT_DIV), 0) << "sample rate not 1 kHz";
    EXPECT_EQ(bus_.reg(Mpu6050::REG_CONFIG) & 0x07, 1) << "DLPF_CFG not 1";
    EXPECT_EQ((bus_.reg(Mpu6050::REG_ACCEL_CONFIG) >> 3) & 0x03, 1) << "accel range not ±4 g";
    EXPECT_EQ((bus_.reg(Mpu6050::REG_GYRO_CONFIG) >> 3) & 0x03, 1) << "gyro range not ±500 °/s";
    EXPECT_EQ(bus_.reg(Mpu6050::REG_INT_ENABLE), 0x01) << "data-ready interrupt not the only one enabled";
    EXPECT_EQ(bus_.reg(Mpu6050::REG_INT_PIN_CFG) & 0x20, 0) << "INT latched instead of pulsed";
    EXPECT_EQ(bus_.reg(Mpu6050::REG_INT_PIN_CFG) & 0x80, 0) << "INT active low";
}

TEST_F(Mpu6050Test, InitializeRejectsWrongWhoAmI) {
    bus_.reg(Mpu6050::REG_WHO_AM_I) = 0x70;

    const auto result{imu_.initialize()};

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), Mpu6050Error::WrongDevice);
}

TEST_F(Mpu6050Test, InitializeReportsBusError) {
    bus_.fail_all();

    const auto result{imu_.initialize()};

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), Mpu6050Error::Bus);
}

TEST_F(Mpu6050Test, ReadSampleConvertsEachFieldToPhysicalUnits) {
    set_raw(ACCEL_X, 8192);
    set_raw(ACCEL_Y, -32768);
    set_raw(ACCEL_Z, 0);
    set_raw(TEMPERATURE, 340);
    set_raw(GYRO_X, 131);
    set_raw(GYRO_Y, -32768);
    set_raw(GYRO_Z, 0);

    const auto sample{imu_.read_sample()};

    ASSERT_TRUE(sample.has_value());
    EXPECT_EQ(sample->accel_ug[0], 1'000'000);
    EXPECT_EQ(sample->accel_ug[1], -4'000'000);
    EXPECT_EQ(sample->accel_ug[2], 0);
    EXPECT_EQ(sample->gyro_mdps[0], 2000);
    EXPECT_EQ(sample->gyro_mdps[1], -500'275);
    EXPECT_EQ(sample->gyro_mdps[2], 0);
    EXPECT_EQ(sample->temperature_centi_c, 3753);
}

TEST_F(Mpu6050Test, ReadSampleMapsRawZeroTemperatureToOffset) {
    set_raw(TEMPERATURE, 0);

    const auto sample{imu_.read_sample()};

    ASSERT_TRUE(sample.has_value());
    EXPECT_EQ(sample->temperature_centi_c, 3653);
}

TEST_F(Mpu6050Test, ReadSampleReportsBusError) {
    bus_.fail_all();

    const auto sample{imu_.read_sample()};

    ASSERT_FALSE(sample.has_value());
    EXPECT_EQ(sample.error(), Mpu6050Error::Bus);
}

} // namespace
} // namespace pico_imu
