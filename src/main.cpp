// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#include <cstdint>
#include <cstdio>
#include <optional>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "pico/error.h"
#include "pico/stdlib.h"
#include "tusb.h" // IWYU pragma: keep

#include "src/hal/pico_i2c_bus.h"
#include "src/imu/mpu6050.h"
#include "src/usb/sensor_hub.h"
#include "src/usb/usb_descriptors.h"
#include "src/util/status_led.h"

namespace {

constexpr std::uint32_t LED_PIN{25};
constexpr std::uint32_t I2C_SDA_PIN{4};
constexpr std::uint32_t I2C_SCL_PIN{5};
constexpr std::uint32_t IMU_INT_PIN{6};
constexpr std::uint32_t I2C_BAUDRATE_HZ{400'000};

constexpr std::uint64_t SENSOR_RETRY_INTERVAL_US{500'000};
// Samples are not read right after configuration, while the sensor switches
// to the PLL clock and the gyro starts up (~30 ms).
constexpr std::uint64_t SENSOR_STARTUP_US{50'000};
// The sensor pulses INT every millisecond, so a long silence means it lost
// power even though no I²C transfer failed.
constexpr std::uint64_t DATA_READY_TIMEOUT_US{100'000};

// Written by the INT edge IRQ. Read with interrupts disabled, since the 64-bit
// timestamp is not stored atomically.
volatile std::uint64_t data_ready_timestamp_us{0};
volatile bool data_ready{false};

void on_data_ready(uint gpio, std::uint32_t event_mask) {
    (void)gpio;
    (void)event_mask;
    data_ready_timestamp_us = time_us_64();
    data_ready = true;
}

// Only the latest edge is kept: if a sample is still pending when the next
// one arrives, the older one is dropped.
std::optional<std::uint64_t> take_data_ready() {
    const std::uint32_t saved_irq{save_and_disable_interrupts()};
    std::optional<std::uint64_t> timestamp_us{};
    if (data_ready) {
        timestamp_us = data_ready_timestamp_us;
        data_ready = false;
    }
    restore_interrupts(saved_irq);
    return timestamp_us;
}

void print_error(pico_imu::Mpu6050Error error, const pico_imu::PicoI2cBus& bus) {
    if (error == pico_imu::Mpu6050Error::WrongDevice) {
        std::printf("unexpected WHO_AM_I");
        return;
    }
    const std::optional<pico_imu::I2cFailure>& failure{bus.last_failure()};
    if (!failure) {
        std::printf("I2C error");
        return;
    }
    const char* step{failure->step == pico_imu::I2cFailure::Step::Write ? "write" : "read"};
    switch (failure->code) {
        case PICO_ERROR_TIMEOUT:
            std::printf("I2C %s timed out", step);
            break;
        case PICO_ERROR_GENERIC:
            std::printf("I2C %s aborted (NACK or arbitration lost)", step);
            break;
        default:
            std::printf("I2C %s transferred only %d bytes", step, failure->code);
            break;
    }
}

void init_data_ready_irq() {
    gpio_init(IMU_INT_PIN);
    gpio_set_dir(IMU_INT_PIN, GPIO_IN);
    gpio_pull_down(IMU_INT_PIN);
    gpio_set_irq_enabled_with_callback(IMU_INT_PIN, GPIO_IRQ_EDGE_RISE, true, &on_data_ready);
}

// Tracks whether the MPU6050 is up and brings it back after failures.
class SensorSupervisor {
  public:
    SensorSupervisor(pico_imu::PicoI2cBus& bus, pico_imu::Mpu6050& imu, pico_imu::SensorHub& hub)
        : bus_{bus},
          imu_{imu},
          hub_{hub} {}

    bool healthy() const { return healthy_; }

    void poll(std::uint64_t now_us) {
        const std::optional<std::uint64_t> sample_timestamp_us{take_data_ready()};
        if (!healthy_) {
            if (!last_attempt_us_ || now_us - *last_attempt_us_ >= SENSOR_RETRY_INTERVAL_US) {
                try_initialize(now_us);
            }
            return;
        }
        if (now_us < ready_at_us_) {
            last_sample_us_ = now_us;
            return;
        }
        if (!sample_timestamp_us) {
            if (now_us - last_sample_us_ >= DATA_READY_TIMEOUT_US) {
                std::printf("MPU6050 lost: no data-ready interrupt\n");
                mark_down(now_us);
            }
            return;
        }
        last_sample_us_ = now_us;
        const auto sample{imu_.read_sample()};
        if (!sample) {
            std::printf("MPU6050 lost: ");
            print_error(sample.error(), bus_);
            std::printf("\n");
            mark_down(now_us);
            return;
        }
        hub_.update(*sample, *sample_timestamp_us);
    }

  private:
    void try_initialize(std::uint64_t now_us) {
        last_attempt_us_ = now_us;
        if (bus_.recover()) {
            std::printf("I2C bus recovered: SDA was held low\n");
        }
        const auto result{imu_.initialize()};
        if (!result) {
            if (!init_failure_logged_) {
                std::printf("MPU6050 not responding (");
                print_error(result.error(), bus_);
                std::printf("), retrying\n");
                init_failure_logged_ = true;
            }
            return;
        }
        std::printf("MPU6050 detected\n");
        healthy_ = true;
        init_failure_logged_ = false;
        ready_at_us_ = now_us + SENSOR_STARTUP_US;
        last_sample_us_ = now_us;
        (void)take_data_ready();
        hub_.set_sensor_available(true);
    }

    void mark_down(std::uint64_t now_us) {
        healthy_ = false;
        last_attempt_us_ = now_us;
        hub_.set_sensor_available(false);
    }

    pico_imu::PicoI2cBus& bus_;
    pico_imu::Mpu6050& imu_;
    pico_imu::SensorHub& hub_;
    bool healthy_{false};
    bool init_failure_logged_{false};
    std::optional<std::uint64_t> last_attempt_us_{};
    std::uint64_t last_sample_us_{0};
    std::uint64_t ready_at_us_{0};
};

} // namespace

int main() {
    stdio_init_all();
    std::printf("\npico-imu: MPU6050 to USB HID sensor hub\n");

    pico_imu::StatusLed led{LED_PIN};
    pico_imu::PicoI2cBus bus{*i2c0, {.sda = I2C_SDA_PIN, .scl = I2C_SCL_PIN}, I2C_BAUDRATE_HZ};
    std::printf("I2C clock: %lu Hz\n", static_cast<unsigned long>(bus.actual_baudrate_hz()));
    init_data_ready_irq();
    tusb_init();

    pico_imu::Mpu6050 imu{bus};
    pico_imu::SensorHub& hub{pico_imu::sensor_hub()};
    SensorSupervisor supervisor{bus, imu, hub};

    while (true) {
        tud_task();
        const std::uint64_t now_us{time_us_64()};
        supervisor.poll(now_us);
        if (tud_hid_ready()) {
            if (const std::optional<pico_imu::InputReport> report{hub.next_report(now_us)}) {
                (void)tud_hid_report(
                    report->report_id, report->payload.data(), static_cast<std::uint16_t>(report->payload.size()));
            }
        }
        led.update(now_us, supervisor.healthy());
    }

    return 0;
}
