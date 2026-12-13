// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#ifndef IMU_TEST_FAKE_I2C_BUS_H
#define IMU_TEST_FAKE_I2C_BUS_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "src/imu/i2c_bus.h"

namespace pico_imu {

// A single device with an auto-incrementing register file. The first byte of
// every write selects the register; the remaining bytes are stored from there.
class FakeI2cBus : public I2cBus {
  public:
    explicit FakeI2cBus(std::uint8_t device_address)
        : device_address_{device_address} {}

    bool write(std::uint8_t address, std::span<const std::uint8_t> data) override {
        if (!responds(address) || data.empty()) {
            return false;
        }
        for (std::size_t i{1}; i < data.size(); ++i) {
            registers_[(data[0] + i - 1) % registers_.size()] = data[i];
        }
        return true;
    }

    bool write_read(std::uint8_t address, std::span<const std::uint8_t> tx, std::span<std::uint8_t> rx) override {
        if (!responds(address) || tx.size() != 1) {
            return false;
        }
        for (std::size_t i{0}; i < rx.size(); ++i) {
            rx[i] = registers_[(tx[0] + i) % registers_.size()];
        }
        return true;
    }

    std::uint8_t& reg(std::uint8_t index) { return registers_[index]; }

    // Every transaction from now on fails, as with a disconnected device.
    void fail_all() { failing_ = true; }

  private:
    bool responds(std::uint8_t address) const { return !failing_ && address == device_address_; }

    std::uint8_t device_address_;
    std::array<std::uint8_t, 256> registers_{};
    bool failing_{false};
};

} // namespace pico_imu

#endif // IMU_TEST_FAKE_I2C_BUS_H
