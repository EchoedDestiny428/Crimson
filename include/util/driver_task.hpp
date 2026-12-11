#pragma once

#include <cstdint>

// Driver-control tasks that run for as long as driver control lasts.
namespace util {

bool driver_control_active();

void start_driver_task(const char* name, void (*update)(), void (*stop)() = nullptr);

}
