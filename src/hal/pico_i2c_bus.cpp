// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#include "src/hal/pico_i2c_bus.h"

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>

#include "hardware/gpio.h"
#include "pico/time.h"

namespace pico_imu {
namespace {

// A 14-byte burst read takes ~0.4 ms at 400 kHz; the margin covers slow edges
// and clock stretching.
constexpr std::uint32_t TRANSFER_TIMEOUT_US{10'000};

// Up to 8 data bits plus the ACK clock let a device finish the byte it is
// sending and release SDA.
constexpr std::size_t RECOVERY_CLOCK_PULSES{9};
// Half a 100 kHz period, slow enough for any I²C device.
constexpr std::uint32_t RECOVERY_HALF_PERIOD_US{5};

// Emulates an open-drain output: drive low, or release to the pull-up.
void drive_low(std::uint32_t pin) { gpio_set_dir(pin, GPIO_OUT); }
void release(std::uint32_t pin) { gpio_set_dir(pin, GPIO_IN); }

} // namespace

PicoI2cBus::PicoI2cBus(i2c_inst_t& i2c, Pins pins, std::uint32_t baudrate_hz)
    : i2c_{i2c},
      pins_{pins},
      baudrate_hz_{baudrate_hz} {
    init_controller();
}

bool PicoI2cBus::write(std::uint8_t address, std::span<const std::uint8_t> data) {
    const int written{i2c_write_timeout_us(&i2c_, address, data.data(), data.size(), false, TRANSFER_TIMEOUT_US)};
    if (written != static_cast<int>(data.size())) {
        last_failure_ = I2cFailure{.step = I2cFailure::Step::Write, .code = written};
        return false;
    }
    return true;
}

bool PicoI2cBus::write_read(std::uint8_t address, std::span<const std::uint8_t> tx, std::span<std::uint8_t> rx) {
    const int written{i2c_write_timeout_us(&i2c_, address, tx.data(), tx.size(), true, TRANSFER_TIMEOUT_US)};
    if (written != static_cast<int>(tx.size())) {
        last_failure_ = I2cFailure{.step = I2cFailure::Step::Write, .code = written};
        return false;
    }
    const int read{i2c_read_timeout_us(&i2c_, address, rx.data(), rx.size(), false, TRANSFER_TIMEOUT_US)};
    if (read != static_cast<int>(rx.size())) {
        last_failure_ = I2cFailure{.step = I2cFailure::Step::Read, .code = read};
        return false;
    }
    return true;
}

bool PicoI2cBus::recover() {
    i2c_deinit(&i2c_);
    for (const std::uint32_t pin : {pins_.sda, pins_.scl}) {
        gpio_set_function(pin, GPIO_FUNC_SIO);
        gpio_put(pin, false);
        release(pin);
    }
    sleep_us(RECOVERY_HALF_PERIOD_US);

    const bool sda_was_stuck{!gpio_get(pins_.sda)};
    for (std::size_t i{0}; i < RECOVERY_CLOCK_PULSES && !gpio_get(pins_.sda); ++i) {
        drive_low(pins_.scl);
        sleep_us(RECOVERY_HALF_PERIOD_US);
        release(pins_.scl);
        sleep_us(RECOVERY_HALF_PERIOD_US);
    }

    // STOP condition (SDA rising while SCL is high) to reset every device's
    // bus state machine.
    drive_low(pins_.scl);
    sleep_us(RECOVERY_HALF_PERIOD_US);
    drive_low(pins_.sda);
    sleep_us(RECOVERY_HALF_PERIOD_US);
    release(pins_.scl);
    sleep_us(RECOVERY_HALF_PERIOD_US);
    release(pins_.sda);
    sleep_us(RECOVERY_HALF_PERIOD_US);

    init_controller();
    return sda_was_stuck;
}

void PicoI2cBus::init_controller() {
    actual_baudrate_hz_ = i2c_init(&i2c_, baudrate_hz_);
    for (const std::uint32_t pin : {pins_.sda, pins_.scl}) {
        gpio_set_function(pin, GPIO_FUNC_I2C);
        // The breakout carries the real pull-ups; these weak ones only keep
        // the lines idle-high while it is unplugged.
        gpio_pull_up(pin);
    }
}

} // namespace pico_imu
