// mock_port.h - software model of an FT232H in MPSSE mode with a JTAG chain behind it (unit tests, no hardware)
//
// FtPort implementation that decodes the MPSSE command stream written by the driver exactly as the chip would, clocks a TAP
// state machine with it and answers reads. The chain is a list of nodes with a 5-bit IR (captures ...00001), IDCODE (IR = 2)
// and BYPASS (everything else); ADBUS pins are modelled as outputs/inputs for the GPIO tests.
#pragma once

#include <stdint.h>
#include <vector>

#include "../src/ft232h.h"

namespace mock {

class MockPort : public jtagbb::FtPort
{
public:
    MockPort();

    // ---- FtPort ----
    bool     open(const jtagbb::Config& cfg) override;
    bool     configure(const jtagbb::Config& cfg) override;
    void     reset() override;
    void     purge() override;
    void     close() override;
    bool     write(const uint8_t* data, uint32_t n) override;
    uint32_t read(uint8_t* data, uint32_t n, unsigned timeout_ms) override;
    bool     is_open() const override { return open_; }

    // ---- knobs and observations for the tests ----
    static MockPort* last;                 // the instance created by the factory
    static bool      fail_open;            // open() fails
    static bool      fail_sync;            // the chip does not answer the synchronisation opcode
    static bool      swallow_reads;        // read() returns nothing (timeout)
    static int       idcode_nodes;         // number of nodes in the chain
    static uint32_t  idcode;               // IDCODE of every node

    std::vector<uint8_t> written;          // everything the driver wrote (without the synchronisation byte)
    unsigned opens, configures, resets, closes;
    unsigned divisor;                      // last 0x86 value
    uint8_t  low_val, low_dir, high_val, high_dir;
    uint8_t  low_in, high_in;              // levels driven from outside on input pins
    unsigned tck_clocks;                   // clocks seen
    std::vector<uint8_t> tms_log;          // TMS level of every clock

    int      tap_state() const { return ph_; }
    uint8_t  ir(int node) const { return ir_[node]; }
    uint8_t  pin_low() const;              // what a probe on ADBUS would see

    static jtagbb::FtPort* factory();

private:
    void     feed(uint8_t b);
    void     clock(int tms, int tdi, int* tdo);
    void     capture(bool ir_scan);

    bool open_;
    std::vector<uint8_t> in_;              // pending (partially received) command stream
    std::vector<uint8_t> out_;             // bytes waiting for read()
    int      ph_;
    std::vector<uint8_t> sr_;
    uint8_t  ir_[8];
};

}  // namespace mock
