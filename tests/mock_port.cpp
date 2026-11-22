// mock_port.cpp - see mock_port.h
#include "mock_port.h"

#include <string.h>

namespace mock {

namespace {

enum { TLR = 0, RTI, SEL_DR, CAP_DR, SHIFT_DR, EXIT1_DR, PAUSE_DR, EXIT2_DR, UPD_DR, SEL_IR, CAP_IR, SHIFT_IR, EXIT1_IR, PAUSE_IR, EXIT2_IR, UPD_IR };

int next_state(int s, int tms)
{
    switch (s)
    {
    case TLR:      return tms ? TLR : RTI;
    case RTI:      return tms ? SEL_DR : RTI;
    case SEL_DR:   return tms ? SEL_IR : CAP_DR;
    case CAP_DR:   return tms ? EXIT1_DR : SHIFT_DR;
    case SHIFT_DR: return tms ? EXIT1_DR : SHIFT_DR;
    case EXIT1_DR: return tms ? UPD_DR : PAUSE_DR;
    case PAUSE_DR: return tms ? EXIT2_DR : PAUSE_DR;
    case EXIT2_DR: return tms ? UPD_DR : SHIFT_DR;
    case UPD_DR:   return tms ? SEL_DR : RTI;
    case SEL_IR:   return tms ? TLR : CAP_IR;
    case CAP_IR:   return tms ? EXIT1_IR : SHIFT_IR;
    case SHIFT_IR: return tms ? EXIT1_IR : SHIFT_IR;
    case EXIT1_IR: return tms ? UPD_IR : PAUSE_IR;
    case PAUSE_IR: return tms ? EXIT2_IR : PAUSE_IR;
    case EXIT2_IR: return tms ? UPD_IR : SHIFT_IR;
    case UPD_IR:   return tms ? SEL_DR : RTI;
    }
    return TLR;
}

}  // namespace

MockPort* MockPort::last = NULL;
bool      MockPort::fail_open = false;
bool      MockPort::fail_sync = false;
bool      MockPort::swallow_reads = false;
int       MockPort::idcode_nodes = 1;
uint32_t  MockPort::idcode = 0x10250001u;

MockPort::MockPort()
    : opens(0), configures(0), resets(0), closes(0), divisor(0), low_val(0), low_dir(0), high_val(0), high_dir(0),
      low_in(0), high_in(0), tck_clocks(0), open_(false), ph_(TLR)
{
    memset(ir_, 0x02, sizeof(ir_));
    last = this;
}

jtagbb::FtPort* MockPort::factory()
{
    return new MockPort();
}

bool MockPort::open(const jtagbb::Config&)
{
    ++opens;
    if (fail_open) return false;
    open_ = true;
    return true;
}

bool MockPort::configure(const jtagbb::Config&)
{
    ++configures;
    in_.clear();
    out_.clear();
    return open_;
}

void MockPort::reset()
{
    ++resets;
    in_.clear();
    out_.clear();
}

void MockPort::purge()
{
    out_.clear();
}

void MockPort::close()
{
    if (open_) ++closes;
    open_ = false;
}

uint8_t MockPort::pin_low() const
{
    return (uint8_t)((low_val & low_dir) | (low_in & ~low_dir));
}

void MockPort::capture(bool ir_scan)
{
    sr_.clear();
    for (int i = 0; i < idcode_nodes; ++i)
    {
        if (ir_scan)
        {
            sr_.push_back(1);
            for (int k = 1; k < 5; ++k) sr_.push_back(0);
        }
        else if (ir_[i] == 0x02)
        {
            for (int k = 0; k < 32; ++k) sr_.push_back((uint8_t)((idcode >> k) & 1u));
        }
        else
            sr_.push_back(0);                 // BYPASS
    }
}

// one TCK: TDO is sampled before the shift (rising edge), the state changes after it
void MockPort::clock(int tms, int tdi, int* tdo)
{
    int t = 0;

    ++tck_clocks;
    tms_log.push_back((uint8_t)tms);
    if (ph_ == CAP_DR) capture(false);
    else if (ph_ == CAP_IR) capture(true);
    if ((ph_ == SHIFT_DR || ph_ == SHIFT_IR) && !sr_.empty())
    {
        t = sr_[0];
        for (size_t k = 1; k < sr_.size(); ++k) sr_[k - 1] = sr_[k];
        sr_[sr_.size() - 1] = (uint8_t)tdi;
    }
    if (tdo) *tdo = t;

    int nx = next_state(ph_, tms);
    if (nx == UPD_IR && ph_ != UPD_IR)
    {
        for (int i = 0; i < idcode_nodes; ++i)
        {
            uint8_t v = 0;
            for (int k = 0; k < 5; ++k) v = (uint8_t)(v | (sr_[(size_t)(i * 5 + k)] << k));
            ir_[i] = v;
        }
    }
    if (nx == TLR) memset(ir_, 0x02, sizeof(ir_));
    ph_ = nx;
}

bool MockPort::write(const uint8_t* data, uint32_t n)
{
    if (!open_) return false;
    for (uint32_t i = 0; i < n; ++i) feed(data[i]);
    return true;
}

uint32_t MockPort::read(uint8_t* data, uint32_t n, unsigned)
{
    if (swallow_reads) return 0;
    uint32_t got = (uint32_t)((out_.size() < n) ? out_.size() : n);
    memcpy(data, out_.data(), got);
    out_.erase(out_.begin(), out_.begin() + got);
    return got;
}

// MPSSE decoder: consumes complete commands from in_
void MockPort::feed(uint8_t b)
{
    in_.push_back(b);
    for (;;)
    {
        if (in_.empty()) return;
        uint8_t op = in_[0];
        size_t need = 1;

        switch (op)
        {
        case 0xAB:
            if (!fail_sync) { out_.push_back(0xFA); out_.push_back(0xAB); }
            in_.erase(in_.begin());
            continue;
        case 0x8A: case 0x8B: case 0x97: case 0x8D: case 0x85: case 0x84: case 0x87:
            written.push_back(op);
            in_.erase(in_.begin());
            continue;
        case 0x81: written.push_back(op); out_.push_back(pin_low()); in_.erase(in_.begin()); continue;
        case 0x83: written.push_back(op); out_.push_back((uint8_t)((high_val & high_dir) | (high_in & ~high_dir))); in_.erase(in_.begin()); continue;
        case 0x80: case 0x82: case 0x86: need = 3; break;
        case 0x4B: case 0x6B: case 0x1B: case 0x3B: need = 3; break;
        case 0x19: case 0x39:
            if (in_.size() < 3) return;
            need = 3 + ((size_t)in_[1] | ((size_t)in_[2] << 8)) + 1;
            break;
        default:
            out_.push_back(0xFA); out_.push_back(op);
            in_.erase(in_.begin());
            continue;
        }
        if (in_.size() < need) return;

        switch (op)
        {
        case 0x80: low_val = in_[1]; low_dir = in_[2]; break;
        case 0x82: high_val = in_[1]; high_dir = in_[2]; break;
        case 0x86: divisor = (unsigned)in_[1] | ((unsigned)in_[2] << 8); break;
        case 0x4B: case 0x6B:
        {
            unsigned n = (unsigned)in_[1] + 1;
            uint8_t v = in_[2];
            uint8_t rd = 0;
            int tdi = (v >> 7) & 1;
            for (unsigned k = 0; k < n; ++k)
            {
                int tdo;
                clock((v >> k) & 1, tdi, &tdo);
                rd = (uint8_t)((rd >> 1) | (tdo << 7));         // the first sampled bit ends up at position 8 - n
            }
            if (op == 0x6B) out_.push_back(rd);
            break;
        }
        case 0x1B: case 0x3B:
        {
            unsigned n = (unsigned)in_[1] + 1;
            uint8_t v = in_[2];
            uint8_t rd = 0;
            for (unsigned k = 0; k < n; ++k)
            {
                int tdo;
                clock(0, (v >> k) & 1, &tdo);
                rd = (uint8_t)((rd >> 1) | (tdo << 7));
            }
            if (op == 0x3B) out_.push_back(rd);
            break;
        }
        case 0x19: case 0x39:
        {
            size_t cnt = ((size_t)in_[1] | ((size_t)in_[2] << 8)) + 1;
            for (size_t i = 0; i < cnt; ++i)
            {
                uint8_t v = in_[3 + i];
                uint8_t rd = 0;
                for (unsigned k = 0; k < 8; ++k)
                {
                    int tdo;
                    clock(0, (v >> k) & 1, &tdo);
                    rd = (uint8_t)((rd >> 1) | (tdo << 7));
                }
                if (op == 0x39) out_.push_back(rd);
            }
            break;
        }
        }
        written.insert(written.end(), in_.begin(), in_.begin() + (std::ptrdiff_t)need);
        in_.erase(in_.begin(), in_.begin() + (std::ptrdiff_t)need);
    }
}

}  // namespace mock
