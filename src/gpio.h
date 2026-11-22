// gpio.h - target control signals on the free FT232H pins
//
//   SDBREQ#   output   write_pin(x, 1)                             asserted when bit 1 of the output byte is 0
//   SDBRDY    input    read_inputs() bit 1                         bit set when the target reports debug ready
//   SYS_RST#  output   write_pin(x, 2)                             asserted when bit 2 of the output byte is 1
//   TRST#     output   write_pin(x, 7), jtag_trst(), reset_tap()   asserted when bit 7 of the output byte is 1
//
// The 8-bit output byte of the jtag_bb.dll API is kept as a "shadow"; every signal is derived from it, so that write_pin() keeps its
// meaning. Pin numbers and polarities come from the [pins] section of the configuration.
#pragma once

#include <stdint.h>

#include "config.h"
#include "ft232h.h"

namespace jtagbb {

// initial shadow: SDBREQ# released (bit 1 = 1), TRST and SYS_RST not asserted
const uint8_t kShadowIdle = 0x02;

class Gpio
{
public:
    Gpio(Mpsse& m, const Config& cfg);

    // directions and idle levels of the control pins (queued, sent with the next transaction)
    // The translator OE (pin_oe) is enabled last, after the idle levels of the other pins, so nothing is driven to the target before that.
    void    init_pins();

    // disables the translator OE (their outputs go high-impedance); the target lines are then held by the pull-ups of the target board
    void    disable_oe();

    // output byte interface
    void    write_pin(bool assert_pin, unsigned pin);   // pin 0..7 of the output byte; pin >= 8 does nothing
    void    write_outputs();                            // re-applies the current byte
    void    jtag_trst(bool assert_trst);                // bit 7
    uint8_t shadow() const { return shadow_; }

    // named signals
    void    dbreq(bool assert_it);                      // SDBREQ#
    void    sys_reset(bool assert_it);                  // SYS_RST#
    bool    trst_asserted() const;
    bool    dbreq_asserted() const;
    bool    sys_reset_asserted() const;

    // inputs: bit 1 = SDBRDY (the other bits are not connected). Performs a USB transaction.
    uint8_t read_inputs();
    bool    last_read_ok() const { return read_ok_; }

private:
    void    apply();
    void    drive(uint8_t pin, bool asserted, bool active_low);

    Mpsse&        m_;
    const Config& cfg_;
    uint8_t       shadow_;
    bool          read_ok_;
};

}  // namespace jtagbb
