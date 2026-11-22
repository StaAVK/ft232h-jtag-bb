// tap_controller.cpp - see tap_controller.h
#include "tap_controller.h"

#include <string.h>

#include "logging.h"

namespace jtagbb {

namespace {

// CMD[current][target], 8 bytes per row (six states, two padding bytes), from the original table at 0x40...
const uint8_t kCmdTable[48] =
{
    0x7F, 0x00, 0x0A, 0x16, 0x17, 0x1B, 0x8B, 0xC0,   // TLR
    0x7F, 0x00, 0x05, 0x0B, 0x10, 0x18, 0x8B, 0xC0,   // RTI
    0x7F, 0x03, 0x17, 0x2F, 0x20, 0x1E, 0x8B, 0xC0,   // PAUSE_DR
    0x7F, 0x03, 0x17, 0x2F, 0x1C, 0x20, 0x8B, 0xC0,   // PAUSE_IR
    0x7F, 0x03, 0x01, 0x2F, 0x00, 0x0F, 0x8B, 0xC0,   // SHIFT_DR
    0x7F, 0x03, 0x17, 0x01, 0x07, 0x00, 0x8B, 0xC0    // SHIFT_IR
};

const char* const kPhName[17] =
{
    "TLR", "RTI", "SEL_DR", "CAP_DR", "SHIFT_DR", "EXIT1_DR", "PAUSE_DR", "EXIT2_DR", "UPD_DR",
    "SEL_IR", "CAP_IR", "SHIFT_IR", "EXIT1_IR", "PAUSE_IR", "EXIT2_IR", "UPD_IR", "?"
};

int ph_to_api(int ph)
{
    switch (ph)
    {
    case PH_TLR:      return ST_TLR;
    case PH_RTI:      return ST_RTI;
    case PH_PAUSE_DR: return ST_PAUSE_DR;
    case PH_PAUSE_IR: return ST_PAUSE_IR;
    case PH_SHIFT_DR: return ST_SHIFT_DR;
    case PH_SHIFT_IR: return ST_SHIFT_IR;
    }
    return -1;
}

void tms_bits(char* dst, uint32_t v, unsigned n)
{
    unsigned i;
    for (i = 0; i < n && i < 31; ++i) dst[i] = ((v >> i) & 1) ? '1' : '0';
    dst[i] = '\0';
}

// shortest TMS paths between all pairs of the 16 states (breadth first search, TMS = 0 tried first)
struct PathTable
{
    uint8_t  len[16][16];
    uint32_t bits[16][16];
    bool     ready;
};

PathTable g_paths = { {{0}}, {{0}}, false };

void build_paths()
{
    int from;

    if (g_paths.ready) return;
    for (from = 0; from < 16; ++from)
    {
        int queue[16];
        int head = 0, tail = 0;
        bool seen[16];
        int i;

        for (i = 0; i < 16; ++i) seen[i] = false;
        seen[from] = true;
        queue[tail++] = from;
        g_paths.len[from][from] = 0;
        g_paths.bits[from][from] = 0;
        while (head < tail)
        {
            int s = queue[head++];
            int tms;
            for (tms = 0; tms < 2; ++tms)
            {
                int n = ph_next_state(s, tms);
                if (seen[n]) continue;
                seen[n] = true;
                g_paths.len[from][n] = (uint8_t)(g_paths.len[from][s] + 1);
                g_paths.bits[from][n] = g_paths.bits[from][s] | ((uint32_t)tms << g_paths.len[from][s]);
                queue[tail++] = n;
            }
        }
    }
    g_paths.ready = true;
}

}  // namespace

int ph_next_state(int s, int tms)
{
    switch (s)
    {
    case PH_TLR:      return tms ? PH_TLR : PH_RTI;
    case PH_RTI:      return tms ? PH_SEL_DR : PH_RTI;
    case PH_SEL_DR:   return tms ? PH_SEL_IR : PH_CAP_DR;
    case PH_CAP_DR:   return tms ? PH_EXIT1_DR : PH_SHIFT_DR;
    case PH_SHIFT_DR: return tms ? PH_EXIT1_DR : PH_SHIFT_DR;
    case PH_EXIT1_DR: return tms ? PH_UPD_DR : PH_PAUSE_DR;
    case PH_PAUSE_DR: return tms ? PH_EXIT2_DR : PH_PAUSE_DR;
    case PH_EXIT2_DR: return tms ? PH_UPD_DR : PH_SHIFT_DR;
    case PH_UPD_DR:   return tms ? PH_SEL_DR : PH_RTI;
    case PH_SEL_IR:   return tms ? PH_TLR : PH_CAP_IR;
    case PH_CAP_IR:   return tms ? PH_EXIT1_IR : PH_SHIFT_IR;
    case PH_SHIFT_IR: return tms ? PH_EXIT1_IR : PH_SHIFT_IR;
    case PH_EXIT1_IR: return tms ? PH_UPD_IR : PH_PAUSE_IR;
    case PH_PAUSE_IR: return tms ? PH_EXIT2_IR : PH_PAUSE_IR;
    case PH_EXIT2_IR: return tms ? PH_UPD_IR : PH_SHIFT_IR;
    case PH_UPD_IR:   return tms ? PH_SEL_DR : PH_RTI;
    }
    return PH_UNKNOWN;
}

const char* api_state_name(uint8_t s)
{
    switch (s)
    {
    case ST_TLR:      return "TLR";
    case ST_RTI:      return "RTI";
    case ST_PAUSE_DR: return "PAUSE_DR";
    case ST_PAUSE_IR: return "PAUSE_IR";
    case ST_SHIFT_DR: return "SHIFT_DR";
    case ST_SHIFT_IR: return "SHIFT_IR";
    case ST_UNKNOWN:  return "UNKNOWN";
    }
    return "INVALID";
}

const char* ph_state_name(int s)
{
    return (s >= 0 && s <= 16) ? kPhName[s] : "?";
}

int api_to_ph(uint8_t s)
{
    switch (s)
    {
    case ST_TLR:      return PH_TLR;
    case ST_RTI:      return PH_RTI;
    case ST_PAUSE_DR: return PH_PAUSE_DR;
    case ST_PAUSE_IR: return PH_PAUSE_IR;
    case ST_SHIFT_DR: return PH_SHIFT_DR;
    case ST_SHIFT_IR: return PH_SHIFT_IR;
    }
    return -1;
}

// ============================================================================
// TapController: clean 16-state engine
// ============================================================================

TapController::TapController(Mpsse& m, unsigned chunk_bytes)
    : m_(m), chunk_(chunk_bytes ? chunk_bytes : 4096), state_(PH_UNKNOWN), clocks_(0)
{
    build_paths();
}

unsigned TapController::path(int from, int to, uint32_t* tms)
{
    build_paths();
    if (from < 0 || from > 15 || to < 0 || to > 15)
    {
        if (tms) *tms = 0;
        return 0;
    }
    if (tms) *tms = g_paths.bits[from][to];
    return g_paths.len[from][to];
}

// emits n clocks of TMS (bit i = clock i) in blocks of at most 7; the state follows. The first block can be a read.
static void emit_blocks(Mpsse& m, int& state, uint32_t& clocks, uint32_t tms, unsigned n, uint8_t tdi, bool read_first,
                        uint32_t* first_off, unsigned* first_n)
{
    unsigned done = 0;
    bool first = true;
    int ones = 0;

    while (done < n)
    {
        unsigned k = (n - done > 7u) ? 7u : (n - done);
        uint8_t byte = (uint8_t)(((tms >> done) & ((1u << k) - 1u)) | (tdi ? 0x80u : 0u));
        uint32_t off = m.queue_tms(byte, k, first && read_first);
        unsigned i;

        if (first)
        {
            if (first_off) *first_off = off;
            if (first_n) *first_n = k;
            first = false;
        }
        for (i = 0; i < k; ++i)
        {
            int bit = (int)((tms >> (done + i)) & 1u);
            if (state == PH_UNKNOWN)
            {
                // five TMS = 1 clocks reach Test-Logic-Reset from any state
                if (bit) { if (++ones >= 5) { state = PH_TLR; ones = 0; } }
                else ones = 0;
            }
            else
                state = ph_next_state(state, bit);
        }
        clocks += k;
        done += k;
    }
}

void TapController::reset()
{
    char t[40];

    emit_blocks(m_, state_, clocks_, 0x1Fu, 5, 0, false, 0, 0);
    state_ = PH_TLR;
    tms_bits(t, 0x1Fu, 5);
    log_line("    TAP reset: 5 clocks tms=%s -> TLR", t);
}

void TapController::clockTms(uint32_t tms, unsigned n, uint8_t tdi)
{
    if (n > 32) n = 32;
    emit_blocks(m_, state_, clocks_, tms, n, tdi, false, 0, 0);
}

uint32_t TapController::moveTo(int target, uint8_t tdi, bool read_first, unsigned* first_clocks)
{
    uint32_t bits = 0;
    uint32_t off = kNoRead;
    unsigned n;
    char t[40];
    int from;

    if (first_clocks) *first_clocks = 0;
    if (target < 0 || target > 15) return kNoRead;
    if (state_ == PH_UNKNOWN) reset();
    from = state_;
    n = path(from, target, &bits);
    if (n == 0) return kNoRead;
    emit_blocks(m_, state_, clocks_, bits, n, tdi, read_first, &off, first_clocks);
    tms_bits(t, bits, n);
    log_line("    MOVE %s -> %s tms=%s (%u clocks, %u block(s))", kPhName[from], kPhName[target], t, n, (n + 6u) / 7u);
    return off;
}

bool TapController::shift(bool ir_scan, uint32_t bits, const uint8_t* tdi, uint8_t* tdo, int end_state, uint8_t fill)
{
    int sh = ir_scan ? PH_SHIFT_IR : PH_SHIFT_DR;
    int exit1 = ir_scan ? PH_EXIT1_IR : PH_EXIT1_DR;
    bool read = tdo != NULL;
    bool stay = (end_state == sh);
    bool ok = true;
    uint32_t nbytes = (bits + 7) >> 3;
    uint32_t pre = stay ? bits : bits - 1;       // bits clocked with TMS = 0
    uint32_t full = pre >> 3;
    unsigned rem = (unsigned)(pre & 7u);
    uint32_t pos = 0;
    uint32_t off_full = kNoRead, off_rem = kNoRead, off_exit = kNoRead;
    unsigned exit_n = 0;
    uint8_t lastbit = 0;

    if (bits == 0) return true;
    if (end_state < 0 || end_state > 15) end_state = PH_RTI;
    stay = (end_state == sh);
    pre = stay ? bits : bits - 1;
    full = pre >> 3;
    rem = (unsigned)(pre & 7u);

    if (read) memset(tdo, 0, nbytes);
    moveTo(sh);

    while (full > chunk_)
    {
        uint32_t off = m_.queue_bytes(tdi ? tdi + pos : (const uint8_t*)NULL, chunk_, fill, read);
        ok = m_.transact() && ok;
        if (read && ok && off != kNoRead) memcpy(tdo + pos, m_.rx() + off, chunk_);
        pos += chunk_;
        full -= chunk_;
    }
    if (full) off_full = m_.queue_bytes(tdi ? tdi + pos : (const uint8_t*)NULL, full, fill, read);
    if (rem)
    {
        uint8_t data = tdi ? tdi[pre >> 3] : fill;
        off_rem = m_.queue_bits((uint8_t)(data & ((1u << rem) - 1u)), rem, read);
    }

    if (!stay)
    {
        uint32_t p = 0;
        unsigned n2 = path(exit1, end_state, &p);
        uint32_t seq = 1u | (p << 1);            // first clock: TMS = 1 leaves Shift (and carries the last bit)
        uint8_t byte = tdi ? tdi[(bits - 1) >> 3] : fill;
        lastbit = (uint8_t)((byte >> ((bits - 1) & 7u)) & 1u);
        emit_blocks(m_, state_, clocks_, seq, 1 + n2, lastbit, read, &off_exit, &exit_n);
        state_ = end_state;
    }
    ok = m_.transact() && ok;

    if (read && ok)
    {
        if (full && off_full != kNoRead) memcpy(tdo + pos, m_.rx() + off_full, full);
        if (rem && off_rem != kNoRead)
        {
            uint8_t v = (uint8_t)(m_.rx()[off_rem] >> (8u - rem));
            tdo[pre >> 3] = (uint8_t)(tdo[pre >> 3] | v);
        }
        if (!stay && off_exit != kNoRead && exit_n)
        {
            uint8_t b = (uint8_t)((m_.rx()[off_exit] >> (8u - exit_n)) & 1u);       // first sampled bit of the block
            tdo[(bits - 1) >> 3] = (uint8_t)(tdo[(bits - 1) >> 3] | (uint8_t)(b << ((bits - 1) & 7u)));
        }
    }
    clocks_ += bits - (stay ? 0u : 1u);            // the last bit was counted with the exit clocks
    log_line("    SHIFT %s %lu bits -> %s%s", ir_scan ? "IR" : "DR", (unsigned long)bits, kPhName[end_state], ok ? "" : " (transport error)");
    return ok;
}

// ============================================================================
// Tap: compat engine, optionally backed by TapController
// ============================================================================

Tap::Tap(Mpsse& m, bool clean, unsigned chunk_bytes)
    : m_(m), clean_(clean), eng_(m, chunk_bytes), state_(ST_UNKNOWN), phys_(PH_UNKNOWN), ones_(0), tck_total_(0), first_n_(7)
{
}

void Tap::jump(uint8_t s)
{
    state_ = s;
    if (clean_)
    {
        int ph = api_to_ph(s);
        if (ph >= 0) eng_.assume(ph);
    }
}

void Tap::reset_tracking()
{
    state_ = ST_UNKNOWN;
    phys_ = PH_UNKNOWN;
    ones_ = 0;
    eng_.forget();
}

void Tap::clock(int tms)
{
    if (phys_ == PH_UNKNOWN)
    {
        // five TMS = 1 clocks reach Test-Logic-Reset from any state
        if (tms) { if (++ones_ >= 5) { phys_ = PH_TLR; ones_ = 0; } }
        else ones_ = 0;
        return;
    }
    phys_ = ph_next_state(phys_, tms);
}

void Tap::note_shift_clocks(uint32_t n)
{
    uint32_t i;
    if (clean_) return;                                   // the engine counts its own clocks
    tck_total_ += n;
    // TMS = 0: Shift states stay, Capture/Run-Test stay or move on; only the unknown state needs the zero run
    for (i = 0; i < n && i < 2; ++i) clock(0);
}

uint32_t Tap::command_clean(uint8_t target, uint8_t tdi, bool read_tdo)
{
    uint32_t off = kNoRead;
    unsigned n = 0;
    int ph = api_to_ph(target);

    log_line("    STATE %s -> %s (%u -> %u)", api_state_name(state_), api_state_name(target), (unsigned)state_, (unsigned)target);
    if (ph < 0)
    {
        log_line("    !! state %u has no physical TAP state: nothing clocked (clean engine)", (unsigned)target);
        state_ = target;
        return kNoRead;
    }
    off = eng_.moveTo(ph, tdi, read_tdo, &n);
    if (n) first_n_ = n;
    state_ = target;
    return off;
}

uint32_t Tap::command(uint8_t target, uint8_t tdi, bool read_tdo)
{
    uint8_t cur = state_;
    uint8_t cmd = 0;
    bool sent = false;
    uint32_t off = kNoRead;
    char tms[8];

    if (clean_) return command_clean(target, tdi, read_tdo);

    first_n_ = 7;
    if (cur <= ST_SHIFT_IR)
    {
        unsigned idx = (unsigned)cur * 8u + (unsigned)target;
        if (idx < 48u)
            cmd = kCmdTable[idx];
        else
            log_line("    !! target outside the command table (original reads adjacent memory); using 0");
        cmd = (uint8_t)(cmd | (uint8_t)(tdi << 7));
        sent = true;
    }
    else if (cur == ST_UNKNOWN)
    {
        cmd = 0x3F;            // the original ignores tdi and target here
        sent = true;
    }

    log_line("    STATE %s -> %s (%u -> %u)%s", api_state_name(cur), api_state_name(target), (unsigned)cur, (unsigned)target,
             sent ? "" : "  no command sent (tracked state invalid)");

    if (sent)
    {
        int i;
        off = m_.queue_tms(cmd, 7, read_tdo);
        for (i = 0; i < 7; ++i) clock((cmd >> i) & 1);
        tck_total_ += 7;
        tms_bits(tms, (uint32_t)(cmd & 0x7F), 7);
        log_line("    CMD 0x%02X tdi=%u tms=%s -> phys=%s", cmd, (unsigned)(cmd >> 7), tms, kPhName[phys_]);
    }

    state_ = target;

    if (sent && phys_ != PH_UNKNOWN && ph_to_api(phys_) != (int)target)
        log_line("    !! physical TAP state differs from the tracked (requested) state");
    return off;
}

}  // namespace jtagbb
