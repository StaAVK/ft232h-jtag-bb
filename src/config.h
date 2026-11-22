// config.h - settings of jtag_bb.dll (FT232H implementation), read from jtag_bb.ini next to the DLL
#pragma once

#include <stdint.h>

namespace jtagbb {

// FT232H pin numbers: 0..7 = ADBUS0..7, 8..15 = ACBUS0..7; kPinNone = signal not connected
const uint8_t kPinNone = 0xFF;

// ADBUS0..3 are taken by the MPSSE JTAG engine
const uint8_t kPinTck = 0;
const uint8_t kPinTdi = 1;
const uint8_t kPinTdo = 2;
const uint8_t kPinTms = 3;

struct Config
{
    // [ft232h] device selection and USB parameters
    int      device_index;          // used when serial and description are empty
    char     serial[32];            // FT_OPEN_BY_SERIAL_NUMBER when not empty
    char     description[64];       // FT_OPEN_BY_DESCRIPTION when not empty
    unsigned latency_ms;            // FT_SetLatencyTimer
    unsigned io_timeout_ms;         // FT_SetTimeouts / read timeout of one transaction
    unsigned chunk_bytes;           // largest data command (bytes) sent before the answer is read (deadlock guard)

    // [pins]
    uint8_t  pin_trst;              // TRST#     (output)
    uint8_t  pin_dbreq;             // SDBREQ#   (output)
    uint8_t  pin_sysrst;            // SYS_RST#  (output)
    uint8_t  pin_dbrdy;             // SDBRDY    (input)
    uint8_t  pin_flag0;             // legacy output bit 0 (Wigglers variant flag): not a target signal, normally not connected
    uint8_t  pin_oe;                // output enable of the level translators (output)
    bool     oe_active_high;
    bool     trst_active_low;
    bool     dbreq_active_low;
    bool     sysrst_active_low;
    bool     dbrdy_active_high;

    // [speed] TCK frequency for the legacy divisor 0..7 (jtag_speed(1..8)); not measured on the original cable
    uint32_t tck_hz[8];

    // [jtag_bb] trace
    bool     tap_clean;             // tap_engine=clean: 16-state TapController instead of the original command table
    bool     trace;
    bool     log_append;
    uint8_t  input_or;              // bits ORed into read_inputs(); OCD Commander wants 0x10 (target power) set
    uint16_t driver_version;        // value returned by jtag_driver_version(); the Macraigor DLLs expect 1, OCD Commander 2.x wants >= 0x2002
    char     log_file[260];
};

// defaults (no ini file)
void config_defaults(Config& c);
// reads <ini_path>; a missing file leaves the defaults. Values out of range are replaced by defaults.
void config_load(Config& c, const char* ini_path);

}  // namespace jtagbb
