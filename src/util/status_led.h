// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Martino Pilia

#ifndef UTIL_STATUS_LED_H
#define UTIL_STATUS_LED_H

#include <cstdint>

#include "pico/stdlib.h" // IWYU pragma: keep

namespace pico_imu {

// Blinks at 1 Hz while healthy and at 5 Hz otherwise. Driven by update() from
// the main loop.
class StatusLed {
  public:
    explicit StatusLed(std::uint32_t pin)
        : pin_{pin} {
        gpio_init(pin_);
        gpio_set_dir(pin_, GPIO_OUT);
        gpio_put(pin_, on_);
    }

    void update(std::uint64_t now_us, bool healthy) {
        const std::uint64_t half_period_us{healthy ? HEALTHY_HALF_PERIOD_US : UNHEALTHY_HALF_PERIOD_US};
        if (now_us - last_toggle_us_ < half_period_us) {
            return;
        }
        last_toggle_us_ = now_us;
        on_ = !on_;
        gpio_put(pin_, on_);
    }

  private:
    static constexpr std::uint64_t HEALTHY_HALF_PERIOD_US{500'000};
    static constexpr std::uint64_t UNHEALTHY_HALF_PERIOD_US{100'000};

    std::uint32_t pin_;
    std::uint64_t last_toggle_us_{0};
    bool on_{false};
};

} // namespace pico_imu

#endif // UTIL_STATUS_LED_H
