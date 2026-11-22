// jtag_shift.cpp - see jtag_shift.h
#include "jtag_shift.h"

#include <string.h>

#include "logging.h"

namespace jtagbb {

Shifter::Shifter(Mpsse& m, Tap& tap, const Config& cfg)
    : m_(m), tap_(tap), cfg_(cfg)
{
    flags.reverse_bytes = false;
    flags.swap16 = false;
    flags.fill = 0;
    flags.alt_table = false;
    memset(wire_, 0, sizeof(wire_));
    memset(cap_, 0, sizeof(cap_));
    memset(scratch_, 0, sizeof(scratch_));
}

// bytes of the caller's buffer -> bytes in transmission order (jtag_driver_configuration bits 0 and 1)
void Shifter::build_wire(const uint8_t* tdi, uint32_t bits)
{
    uint32_t nbytes = bytes_of(bits);
    uint32_t k;

    if (!tdi)
    {
        for (k = 0; k < nbytes; ++k) wire_[k] = flags.fill;
        return;
    }

    if (flags.swap16 && flags.reverse_bytes)
    {
        if (bits < 9u)
        {
            wire_[0] = tdi[0];
        }
        else
        {
            uint32_t words = (bits + 15u) >> 4;
            for (k = 0; k < words; ++k)
            {
                scratch_[2 * k] = tdi[2 * k + 1];
                scratch_[2 * k + 1] = tdi[2 * k];
            }
            for (k = 0; k < nbytes; ++k)
                wire_[k] = scratch_[2 * words - 1 - k];
        }
        return;
    }

    if (flags.swap16 || flags.reverse_bytes)
        log_line("    !! cfg bit0 and bit1 are only coherent together; executed in forward order (original overruns the buffer)");

    for (k = 0; k < nbytes; ++k) wire_[k] = tdi[k];
}

// inverse of build_wire for the captured bytes
void Shifter::unbuild(const uint8_t* w, uint8_t* tdo, uint32_t bits)
{
    uint32_t nbytes = bytes_of(bits);
    uint32_t k;

    if (!tdo) return;
    if (flags.swap16 && flags.reverse_bytes)
    {
        if (bits < 9u)
        {
            tdo[0] = w[0];
        }
        else
        {
            uint32_t words = (bits + 15u) >> 4;
            // scratch[j] = wire[2*words - 1 - j] (zero where no wire byte exists), then undo the pairwise swap
            for (k = 0; k < 2 * words; ++k)
            {
                uint32_t src = 2 * words - 1 - k;
                scratch_[k] = (src < nbytes) ? w[src] : 0;
            }
            for (k = 0; k < words; ++k)
            {
                tdo[2 * k] = scratch_[2 * k + 1];
                if (2 * k + 1 < nbytes) tdo[2 * k + 1] = scratch_[2 * k];
            }
        }
        return;
    }
    for (k = 0; k < nbytes; ++k) tdo[k] = w[k];
}

bool Shifter::scan(ScanKind kind, uint8_t mode, uint16_t bits, const uint8_t* tdi, uint8_t* tdo, uint8_t end_state)
{
    uint32_t nbytes = bytes_of(bits);
    uint32_t nl = (uint32_t)(bits & 7u);
    uint32_t full;
    uint32_t pos = 0;
    uint32_t chunk = cfg_.chunk_bytes;
    uint32_t off_full = kNoRead, off_burst = kNoRead, off_tms = kNoRead;
    uint32_t remaining;
    bool read = (kind != SCAN_OUT) && tdo != NULL;
    bool ok = true;
    uint8_t last;
    uint8_t lastbit;
    uint32_t tck;
    char dump[400];

    if (bits == 0)
    {
        log_line("    !! bits == 0 rejected (original loops ~64K times and overruns the buffer); nothing sent");
        return true;
    }
    if (tap_.clean()) return scan_clean(kind, mode, bits, tdi, tdo, end_state);
    if (nl == 0) nl = 8;
    full = nbytes - 1u;

    tap_.command((uint8_t)(mode == 0 ? ST_SHIFT_IR : ST_SHIFT_DR), 0);          // enter Shift-IR / Shift-DR
    build_wire(kind == SCAN_IN ? (const uint8_t*)NULL : tdi, bits);
    memset(cap_, 0, nbytes);

    tck = 8u * full;
    log_line("    DATA full_bytes=%lu tck=%lu", (unsigned long)full, (unsigned long)tck);

    // whole bytes, in chunks small enough never to stall the USB pipe
    remaining = full;
    while (remaining > chunk)
    {
        uint32_t off = m_.queue_bytes(wire_ + pos, chunk, flags.fill, read);
        ok = m_.transact() && ok;
        if (read && off != kNoRead && ok) memcpy(cap_ + pos, m_.rx() + off, chunk);
        pos += chunk;
        remaining -= chunk;
    }
    if (remaining) off_full = m_.queue_bytes(wire_ + pos, remaining, flags.fill, read);

    last = wire_[nbytes - 1u];
    lastbit = (uint8_t)((last >> (nl - 1u)) & 1u);
    if (nl > 1u)
    {
        off_burst = m_.queue_bits((uint8_t)(last & ((1u << (nl - 1u)) - 1u)), nl - 1u, read);
        log_line("    BURST bits=%lu data=0x%02X", (unsigned long)(nl - 1u), last);
        tck += nl - 1u;
    }

    off_tms = tap_.command(end_state, lastbit, read);
    ok = m_.transact() && ok;

    if (read && ok)
    {
        if (remaining && off_full != kNoRead) memcpy(cap_ + pos, m_.rx() + off_full, remaining);
        if (nl > 1u && off_burst != kNoRead)
            cap_[nbytes - 1u] = (uint8_t)(m_.rx()[off_burst] >> (8u - (nl - 1u)));
        if (off_tms != kNoRead)
        {
            uint8_t tdo_last = (uint8_t)((m_.rx()[off_tms] >> (8u - tap_.first_read_clocks())) & 1u);   // first sampled bit of the block
            cap_[nbytes - 1u] = (uint8_t)(cap_[nbytes - 1u] | (uint8_t)(tdo_last << (nl - 1u)));
        }
    }
    tap_.note_shift_clocks(tck);

    if (kind != SCAN_OUT && tdo)
    {
        if (ok) unbuild(cap_, tdo, bits);
        else    memset(tdo, 0, nbytes);
    }

    format_bytes(dump, sizeof(dump), wire_, nbytes, 48);
    log_line("    WIRE %s lastbit=%u tck(data)=%lu", dump, (unsigned)lastbit, (unsigned long)tck);
    if (kind != SCAN_OUT && tdo)
    {
        format_bytes(dump, sizeof(dump), tdo, nbytes, 48);
        log_line("    TDO  %s%s", dump, ok ? "" : " (transport error: zero-filled)");
    }
    return ok;
}

// clean engine: TapController::shift does the navigation and the data clocking, this layer only handles the buffer order
bool Shifter::scan_clean(ScanKind kind, uint8_t mode, uint16_t bits, const uint8_t* tdi, uint8_t* tdo, uint8_t end_state)
{
    uint32_t nbytes = bytes_of(bits);
    int end = api_to_ph(end_state);
    bool read = (kind != SCAN_OUT) && tdo != NULL;
    bool ok;
    char dump[400];

    if (end < 0)
    {
        log_line("    !! end_state %u has no physical TAP state, Run-Test/Idle used (clean engine)", (unsigned)end_state);
        end = PH_RTI;
    }
    build_wire(kind == SCAN_IN ? (const uint8_t*)NULL : tdi, bits);
    memset(cap_, 0, nbytes);

    ok = tap_.engine().shift(mode == 0, bits, wire_, read ? cap_ : (uint8_t*)NULL, end, flags.fill);
    tap_.jump((uint8_t)(end == PH_TLR ? ST_TLR : end == PH_RTI ? ST_RTI : end == PH_PAUSE_DR ? ST_PAUSE_DR :
                        end == PH_PAUSE_IR ? ST_PAUSE_IR : end == PH_SHIFT_DR ? ST_SHIFT_DR : ST_SHIFT_IR));

    if (kind != SCAN_OUT && tdo)
    {
        if (ok) unbuild(cap_, tdo, bits);
        else    memset(tdo, 0, nbytes);
    }
    format_bytes(dump, sizeof(dump), wire_, nbytes, 48);
    log_line("    WIRE %s", dump);
    if (kind != SCAN_OUT && tdo)
    {
        format_bytes(dump, sizeof(dump), tdo, nbytes, 48);
        log_line("    TDO  %s%s", dump, ok ? "" : " (transport error: zero-filled)");
    }
    return ok;
}

bool Shifter::scan_only(uint16_t bits, const uint8_t* tdi, uint8_t* tdo)
{
    uint32_t nbytes = bytes_of(bits);
    uint32_t nl = (uint32_t)(bits & 7u);
    uint32_t full;
    uint32_t pos = 0;
    uint32_t chunk = cfg_.chunk_bytes;
    uint32_t off_full = kNoRead, off_rest = kNoRead;
    bool read = tdo != NULL;
    bool ok = true;
    char dump[400];

    if (bits == 0)
    {
        log_line("    !! bits == 0 rejected (original loops ~2^32 times in the fast path); nothing sent");
        return true;
    }
    if (nl == 0) nl = 8;
    full = nbytes - 1u;

    build_wire(tdi, bits);
    memset(cap_, 0, nbytes);

    while (full > chunk)
    {
        uint32_t off = m_.queue_bytes(wire_ + pos, chunk, flags.fill, read);
        ok = m_.transact() && ok;
        if (read && off != kNoRead && ok) memcpy(cap_ + pos, m_.rx() + off, chunk);
        pos += chunk;
        full -= chunk;
    }
    if (full) off_full = m_.queue_bytes(wire_ + pos, full, flags.fill, read);
    off_rest = m_.queue_bits(wire_[nbytes - 1u], nl, read);        // the remaining 1..8 bits, TMS stays 0
    ok = m_.transact() && ok;

    if (read && ok)
    {
        if (full && off_full != kNoRead) memcpy(cap_ + pos, m_.rx() + off_full, full);
        if (off_rest != kNoRead) cap_[nbytes - 1u] = (uint8_t)(m_.rx()[off_rest] >> (8u - nl));
    }
    tap_.note_shift_clocks(bits);

    if (tdo)
    {
        if (ok) unbuild(cap_, tdo, bits);
        else    memset(tdo, 0, nbytes);
    }
    format_bytes(dump, sizeof(dump), wire_, nbytes, 48);
    log_line("    SHIFT bits=%u (TMS=0, no state change, current phys=%d) WIRE %s", (unsigned)bits, tap_.physical(), dump);
    return ok;
}

bool Shifter::scan_partial(uint8_t mode, uint16_t bits_out, uint16_t start_bit, uint16_t bits_in, const uint8_t* tdi,
                           uint8_t* tdo, uint8_t run_to_end, uint8_t end_state)
{
    uint32_t nbytes;
    uint32_t skip;
    uint32_t cap;
    uint32_t nl;
    uint32_t k;
    uint32_t clocked = 0;          // whole bytes clocked before the end command
    bool     early = false;
    uint32_t window_first = 0;
    uint32_t window_count = 0;     // how many of the clocked bytes are returned (the others become 0xCC)
    uint32_t cap_left;
    uint32_t skip_left;
    uint32_t off_full = kNoRead, off_burst = kNoRead, off_tms = kNoRead;
    uint8_t  lastbit = 0;
    bool     ok = true;
    bool     read = tdo != NULL;
    uint32_t idx;
    char     dump[400];

    if (bits_out == 0)
    {
        log_line("    !! bits_out == 0 rejected; nothing sent");
        return true;
    }

    nbytes = bytes_of(bits_out);
    skip = bytes_of((uint32_t)(uint16_t)(start_bit + 1u)) - 1u;
    cap = bytes_of(bits_in) + ((start_bit & 7u) ? 1u : 0u);
    nl = (uint32_t)(bits_out & 7u);
    if (nl == 0) nl = 8;

    // how many whole bytes are clocked and which of them are captured (same rules as the original loop)
    skip_left = skip;
    cap_left = cap;
    clocked = nbytes - 1u;
    window_first = skip;
    for (k = 1; k < nbytes; ++k)
    {
        if (skip_left == 0 && cap_left != 0) { --cap_left; ++window_count; }
        if (skip_left) --skip_left;
        if (cap_left == 0 && run_to_end == 0)
        {
            clocked = k;
            early = true;
            break;
        }
    }

    tap_.command((uint8_t)(mode == 0 ? ST_SHIFT_IR : ST_SHIFT_DR), 0);
    build_wire(tdi, bits_out);
    memset(cap_, 0, nbytes);

    if (clocked) off_full = m_.queue_bytes(wire_, clocked, flags.fill, read);

    if (early)
    {
        log_line("    EARLY EXIT after %lu full byte(s): window captured, run_to_end == 0", (unsigned long)clocked);
        tap_.command(end_state, 0);
        ok = m_.transact();
    }
    else
    {
        uint8_t last = wire_[nbytes - 1u];
        lastbit = (uint8_t)((last >> (nl - 1u)) & 1u);
        if (nl > 1u) off_burst = m_.queue_bits((uint8_t)(last & ((1u << (nl - 1u)) - 1u)), nl - 1u, read);
        off_tms = tap_.command(end_state, lastbit, read);
        ok = m_.transact();
    }

    if (tdo)
    {
        uint32_t last_idx = nbytes - 1u;
        // bytes outside the window: 0xCC (original), inside: captured
        idx = 0;
        for (k = 0; k < clocked; ++k)
        {
            bool inside = (k >= window_first) && (k < window_first + window_count);
            tdo[idx++] = (inside && ok && off_full != kNoRead) ? m_.rx()[off_full + k] : (inside ? 0 : 0xCC);
        }
        if (!early)
        {
            uint8_t v = 0;
            if (ok && read && nl > 1u && off_burst != kNoRead) v = (uint8_t)(m_.rx()[off_burst] >> (8u - (nl - 1u)));
            if (ok && read && off_tms != kNoRead) v = (uint8_t)(v | (uint8_t)(((m_.rx()[off_tms] >> (8u - tap_.first_read_clocks())) & 1u) << (nl - 1u)));
            // the original leaves the last byte 0 unless the capture window still reaches it
            tdo[last_idx] = (cap_left != 0 && skip_left == 0) ? v : 0;
        }
    }

    format_bytes(dump, sizeof(dump), wire_, nbytes, 48);
    log_line("    WIRE %s lastbit=%u", dump, (unsigned)lastbit);
    return ok;
}

}  // namespace jtagbb
