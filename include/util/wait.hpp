#pragma once

#include "pros/rtos.hpp"
#include <cstdint>

namespace util {

// How often wait_until() checks.
inline constexpr std::uint32_t kWaitPollMs = 10;

/** Blocks until done() returns true (true) or timeout_ms passes (false), checking every kWaitPollMs. */
template <typename Done>
bool wait_until(Done done, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    while (!done()) {
        if (pros::millis() - start >= timeout_ms) {
            return false;
        }
        pros::delay(kWaitPollMs);
    }
    return true;
}

}
