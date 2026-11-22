// tap_controller.h - TAP navigation
//
// Two engines share this file:
//
//   Tap            "compat" engine (default): exactly what the original jtag_bb.dll does (0x4090DC). The tracked state (get_state)
//                  is the REQUESTED state, not the one the TAP is really in; transitions use the TMS sequences of the original
//                  6x6 table. A physical 16-state model runs next to it for diagnostics only. Reproduces the reference traces bit by bit.
//
//   TapController  "clean" engine (ini: tap_engine=clean): a real 16-state TAP model. reset(), moveTo(state) along the shortest
//                  TMS sequence and shift(). It guarantees that the TAP
//                  is in the state that the caller asked for; the tracked state is the physical state. The legacy Tap class
//                  delegates to it when the clean engine is selected, so the exported API is the same in both modes.
#pragma once

#include <stdint.h>

#include "ft232h.h"

namespace jtagbb {

// states of the API (jtag_bb.h)
enum ApiState
{
    ST_TLR = 0, ST_RTI = 1, ST_PAUSE_DR = 2, ST_PAUSE_IR = 3, ST_SHIFT_DR = 4, ST_SHIFT_IR = 5, ST_UNKNOWN = 6
};

// physical 16 TAP states (IEEE 1149.1)
enum PhState
{
    PH_TLR = 0, PH_RTI, PH_SEL_DR, PH_CAP_DR, PH_SHIFT_DR, PH_EXIT1_DR, PH_PAUSE_DR, PH_EXIT2_DR, PH_UPD_DR,
    PH_SEL_IR, PH_CAP_IR, PH_SHIFT_IR, PH_EXIT1_IR, PH_PAUSE_IR, PH_EXIT2_IR, PH_UPD_IR, PH_UNKNOWN
};

const char* api_state_name(uint8_t s);
const char* ph_state_name(int s);
int         api_to_ph(uint8_t s);        // -1 when the API state has no physical counterpart (UNKNOWN or out of range)
int         ph_next_state(int s, int tms);

// ---------------------------------------------------------------------------------------------------------------------
// clean 16-state engine
// ---------------------------------------------------------------------------------------------------------------------
class TapController
{
public:
    TapController(Mpsse& m, unsigned chunk_bytes);

    // Test-Logic-Reset: five TMS = 1 clocks from any state (queued)
    void     reset();
    // forgets the position: the next moveTo() starts with reset()
    void     forget() { state_ = PH_UNKNOWN; }
    // the caller knows where the TAP is (state_jump)
    void     assume(int s) { state_ = s; }

    // moves to target along the shortest TMS path (nothing is clocked when already there). tdi = level of TDI during the clocks.
    // read_first: the first block is a "TMS with read" command; its rx offset is returned and *first_clocks = its length.
    uint32_t moveTo(int target, uint8_t tdi = 0, bool read_first = false, unsigned* first_clocks = 0);

    // clocks an arbitrary TMS sequence (bit i of tms = clock i, n up to 32), in MPSSE blocks of at most 7 clocks; the state model follows
    void     clockTms(uint32_t tms, unsigned n, uint8_t tdi = 0);

    // Shifts `bits` (>= 1) through IR or DR, then ends in end_state.
    //   moves to Shift-IR/DR, clocks bits-1 bits with TMS = 0 and the last bit together with the first TMS = 1 of the exit path
    //   (EXIT1 -> ... -> end_state); end_state == the Shift state of the scan keeps shifting (no exit).
    // tdi: bytes, LSB first (NULL: fill byte); tdo: captured bytes (NULL: not read). Returns false on a transport error.
    bool     shift(bool ir_scan, uint32_t bits, const uint8_t* tdi, uint8_t* tdo, int end_state, uint8_t fill);

    int      state() const { return state_; }
    uint32_t clocks() const { return clocks_; }
    // shortest path (number of clocks and TMS bits, bit i = clock i) between two states
    static unsigned path(int from, int to, uint32_t* tms);

private:
    Mpsse&   m_;
    unsigned chunk_;
    int      state_;
    uint32_t clocks_;
};

// ---------------------------------------------------------------------------------------------------------------------
// compat engine (the original behaviour) with the clean engine behind it on demand
// ---------------------------------------------------------------------------------------------------------------------
class Tap
{
public:
    Tap(Mpsse& m, bool clean = false, unsigned chunk_bytes = 4096);

    bool    clean() const { return clean_; }
    TapController& engine() { return eng_; }

    uint8_t state() const { return state_; }
    void    jump(uint8_t s);                               // state_jump: only the tracked state changes
    void    reset_tracking();                              // tracked state UNKNOWN, physical state unknown

    // moves from the tracked state to target (queued, not sent); tdi is the TDI level during the (first) command.
    // Returns the rx offset of the raw TMS-read byte when read_tdo is true, otherwise kNoRead.
    uint32_t command(uint8_t target, uint8_t tdi, bool read_tdo = false);
    // number of clocks of the block that was read: the first sampled TDO bit sits at position 8 - n of the raw byte
    unsigned first_read_clocks() const { return first_n_; }

    // clocks that happen outside command(): data shifting keeps the physical model in step
    void    note_shift_clocks(uint32_t n);                 // n clocks with TMS = 0

    int      physical() const { return clean_ ? eng_.state() : phys_; }
    uint32_t tck_total() const { return tck_total_ + eng_.clocks(); }

private:
    void    clock(int tms);
    uint32_t command_clean(uint8_t target, uint8_t tdi, bool read_tdo);

    Mpsse&   m_;
    bool     clean_;
    TapController eng_;
    uint8_t  state_;
    int      phys_;
    int      ones_;
    uint32_t tck_total_;
    unsigned first_n_;
};

}  // namespace jtagbb
