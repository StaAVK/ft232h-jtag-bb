// jtag_shift.h - data shifting (scan_out / scan_in / scan_io / scan_only / scan_in_partial)
//
// Scans are split into the same steps as in the original DLL, so the TCK count and the traces match the reference.
#pragma once

#include <stdint.h>

#include "config.h"
#include "ft232h.h"
#include "tap_controller.h"

namespace jtagbb {

enum ScanKind { SCAN_OUT = 0, SCAN_IN = 1, SCAN_IO = 2 };

// jtag_driver_configuration() flags that influence shifting
struct ShiftFlags
{
    bool reverse_bytes;       // bit 0
    bool swap16;              // bit 1
    uint8_t fill;             // bit 2: filler TDI byte 0x00 / 0xFF
    bool alt_table;           // bit 3: alternate TAP table (not modelled, as in the reference DLL)
};

class Shifter
{
public:
    Shifter(Mpsse& m, Tap& tap, const Config& cfg);

    ShiftFlags flags;

    // false on a transport error (the output buffer is then zero-filled)
    bool scan(ScanKind kind, uint8_t mode, uint16_t bits, const uint8_t* tdi, uint8_t* tdo, uint8_t end_state);
    bool scan_only(uint16_t bits, const uint8_t* tdi, uint8_t* tdo);
    bool scan_partial(uint8_t mode, uint16_t bits_out, uint16_t start_bit, uint16_t bits_in, const uint8_t* tdi, uint8_t* tdo,
                      uint8_t run_to_end, uint8_t end_state);

    static uint32_t bytes_of(uint32_t bits) { return (bits >> 3) + ((bits & 7u) != 0u); }

private:
    enum { kMaxBytes = 8192 };

    void build_wire(const uint8_t* tdi, uint32_t bits);
    void unbuild(const uint8_t* wire_tdo, uint8_t* tdo, uint32_t bits);
    bool scan_clean(ScanKind kind, uint8_t mode, uint16_t bits, const uint8_t* tdi, uint8_t* tdo, uint8_t end_state);
    Mpsse&        m_;
    Tap&          tap_;
    const Config& cfg_;
    uint8_t       wire_[kMaxBytes];       // bytes in transmission order
    uint8_t       cap_[kMaxBytes];        // captured bytes in transmission order
    uint8_t       scratch_[kMaxBytes + 4];
};

}  // namespace jtagbb
