// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#ifndef HAL_PICO_I2C_BUS_H
#define HAL_PICO_I2C_BUS_H

#include <cstdint>
#include <optional>
#include <span>

#include "hardware/i2c.h"

#include "src/imu/i2c_bus.h"

namespace pico_imu {

struct I2cFailure {
    enum class Step : std::uint8_t {
        Write,
        Read,
    };

    Step step;
    // PICO_ERROR_* code, or the byte count of a short transfer.
    int code;
};

// Every transfer has a timeout, so a stuck bus becomes an error, not a hang.
class PicoI2cBus : public I2cBus {
  public:
    struct Pins {
        std::uint32_t sda;
        std::uint32_t scl;
    };

    // Sets up the controller and the pins.
    PicoI2cBus(i2c_inst_t& i2c, Pins pins, std::uint32_t baudrate_hz);

    [[nodiscard]] bool write(std::uint8_t address, std::span<const std::uint8_t> data) override;

    [[nodiscard]] bool
    write_read(std::uint8_t address, std::span<const std::uint8_t> tx, std::span<std::uint8_t> rx) override;

    // Frees a bus left with SDA held low by a device stuck mid-byte after an
    // aborted transfer, then resets the controller. Returns whether SDA was
    // held low.
    bool recover();

    std::uint32_t actual_baudrate_hz() const { return actual_baudrate_hz_; }

    const std::optional<I2cFailure>& last_failure() const { return last_failure_; }

  private:
    void init_controller();

    i2c_inst_t& i2c_;
    Pins pins_;
    std::uint32_t baudrate_hz_;
    std::uint32_t actual_baudrate_hz_{0};
    std::optional<I2cFailure> last_failure_{};
};

} // namespace pico_imu

#endif // HAL_PICO_I2C_BUS_H
