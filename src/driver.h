// driver.h - the single driver instance behind the exported functions of jtag_bb.dll (jtag_api.cpp)
//
// jtag_bb.dll is a global, single-instance, not thread-safe library; the exports serialise on one lock. The functions below are the
// seam used by DllMain and by the unit tests (which replace the FT232H port and the configuration).
#pragma once

#include <stdint.h>

#include "config.h"

namespace jtagbb {

// creates the driver with this configuration (replaces an existing one); nothing is opened on the USB side yet
void driver_create(const Config& cfg, const char* ini_path_for_log);
// closes the FT232H (pins released) and destroys the driver
void driver_destroy();
bool driver_exists();
// number of USB bytes sent / received so far (diagnostics, tests)
uint32_t driver_usb_bytes_written();
uint32_t driver_usb_bytes_read();

}  // namespace jtagbb
