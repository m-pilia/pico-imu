// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#ifndef IMU_I2C_BUS_H
#define IMU_I2C_BUS_H

#include <cstdint>
#include <span>

namespace pico_imu {

class I2cBus {
  public:
    virtual ~I2cBus() = default;

    [[nodiscard]] virtual bool write(std::uint8_t address, std::span<const std::uint8_t> data) = 0;

    // Writes tx, then reads rx after a repeated start (no stop in between).
    [[nodiscard]] virtual bool
    write_read(std::uint8_t address, std::span<const std::uint8_t> tx, std::span<std::uint8_t> rx) = 0;
};

} // namespace pico_imu

#endif // IMU_I2C_BUS_H
