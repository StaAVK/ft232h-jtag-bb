// ft232h.cpp - FT232H transport (D2XX loaded at run time) and the MPSSE command layer; see ft232h.h
#include "ft232h.h"

#include <windows.h>
#include <string.h>
#include <stdio.h>

#include "logging.h"

namespace jtagbb {

// ============================================================================
// D2XX port
// ============================================================================

namespace {

typedef PVOID  FT_HANDLE;
typedef ULONG  FT_STATUS;

const ULONG kFtOk = 0;
const ULONG kFtOpenBySerial = 1;
const ULONG kFtOpenByDescription = 2;
const ULONG kFtPurgeRx = 1;
const ULONG kFtPurgeTx = 2;
const USHORT kFtFlowRtsCts = 0x0100;
const UCHAR kBitModeReset = 0x00;
const UCHAR kBitModeMpsse = 0x02;

typedef FT_STATUS (WINAPI *PFN_FT_Open)(int, FT_HANDLE*);
typedef FT_STATUS (WINAPI *PFN_FT_OpenEx)(PVOID, DWORD, FT_HANDLE*);
typedef FT_STATUS (WINAPI *PFN_FT_Close)(FT_HANDLE);
typedef FT_STATUS (WINAPI *PFN_FT_ResetDevice)(FT_HANDLE);
typedef FT_STATUS (WINAPI *PFN_FT_Purge)(FT_HANDLE, ULONG);
typedef FT_STATUS (WINAPI *PFN_FT_SetUSBParameters)(FT_HANDLE, ULONG, ULONG);
typedef FT_STATUS (WINAPI *PFN_FT_SetChars)(FT_HANDLE, UCHAR, UCHAR, UCHAR, UCHAR);
typedef FT_STATUS (WINAPI *PFN_FT_SetTimeouts)(FT_HANDLE, ULONG, ULONG);
typedef FT_STATUS (WINAPI *PFN_FT_SetLatencyTimer)(FT_HANDLE, UCHAR);
typedef FT_STATUS (WINAPI *PFN_FT_SetFlowControl)(FT_HANDLE, USHORT, UCHAR, UCHAR);
typedef FT_STATUS (WINAPI *PFN_FT_SetBitMode)(FT_HANDLE, UCHAR, UCHAR);
typedef FT_STATUS (WINAPI *PFN_FT_Write)(FT_HANDLE, LPVOID, DWORD, LPDWORD);
typedef FT_STATUS (WINAPI *PFN_FT_Read)(FT_HANDLE, LPVOID, DWORD, LPDWORD);
typedef FT_STATUS (WINAPI *PFN_FT_GetQueueStatus)(FT_HANDLE, LPDWORD);

class D2xxPort : public FtPort
{
public:
    D2xxPort() : dll_(NULL), h_(NULL) { memset(&f_, 0, sizeof(f_)); }
    ~D2xxPort() { close(); if (dll_) FreeLibrary(dll_); }

    bool open(const Config& cfg) override
    {
        FT_STATUS st;

        if (h_) return true;
        if (!load()) return false;
        if (cfg.serial[0])
            st = f_.OpenEx((PVOID)cfg.serial, kFtOpenBySerial, &h_);
        else if (cfg.description[0])
            st = f_.OpenEx((PVOID)cfg.description, kFtOpenByDescription, &h_);
        else
            st = f_.Open(cfg.device_index, &h_);
        if (st != kFtOk)
        {
            log_line("    FT232H: open failed, FT_STATUS=%lu", (unsigned long)st);
            h_ = NULL;
            return false;
        }
        return true;
    }

    bool configure(const Config& cfg) override
    {
        if (!h_) return false;
        bool ok = true;
        ok = ok && f_.ResetDevice(h_) == kFtOk;
        ok = ok && f_.Purge(h_, kFtPurgeRx | kFtPurgeTx) == kFtOk;
        ok = ok && f_.SetUSBParameters(h_, 65536, 65536) == kFtOk;
        ok = ok && f_.SetChars(h_, 0, 0, 0, 0) == kFtOk;
        ok = ok && f_.SetTimeouts(h_, cfg.io_timeout_ms, cfg.io_timeout_ms) == kFtOk;
        ok = ok && f_.SetLatencyTimer(h_, (UCHAR)cfg.latency_ms) == kFtOk;
        ok = ok && f_.SetFlowControl(h_, kFtFlowRtsCts, 0, 0) == kFtOk;
        ok = ok && f_.SetBitMode(h_, 0x00, kBitModeReset) == kFtOk;
        ok = ok && f_.SetBitMode(h_, 0x00, kBitModeMpsse) == kFtOk;
        if (ok)
        {
            Sleep(50);                          // let the MPSSE start (AN_135)
            f_.Purge(h_, kFtPurgeRx | kFtPurgeTx);
        }
        else
            log_line("    FT232H: configure failed");
        return ok;
    }

    void reset() override
    {
        if (!h_) return;
        f_.ResetDevice(h_);
        purge();
    }

    void purge() override
    {
        if (h_) f_.Purge(h_, kFtPurgeRx | kFtPurgeTx);
    }

    void close() override
    {
        if (h_)
        {
            f_.SetBitMode(h_, 0x00, kBitModeReset);
            f_.Close(h_);
            h_ = NULL;
        }
    }

    bool write(const uint8_t* data, uint32_t n) override
    {
        DWORD done = 0;
        if (!h_) return false;
        if (n == 0) return true;
        return f_.Write(h_, (LPVOID)data, n, &done) == kFtOk && done == n;
    }

    uint32_t read(uint8_t* data, uint32_t n, unsigned timeout_ms) override
    {
        DWORD got = 0;
        DWORD avail = 0;
        DWORD start = GetTickCount();

        if (!h_) return 0;
        while (got < n)
        {
            if (f_.GetQueueStatus(h_, &avail) != kFtOk) break;
            if (avail)
            {
                DWORD want = (avail > n - got) ? (n - got) : avail;
                DWORD r = 0;
                if (f_.Read(h_, data + got, want, &r) != kFtOk) break;
                got += r;
                continue;
            }
            if (GetTickCount() - start > timeout_ms) break;
            Sleep(0);
        }
        return got;
    }

    bool is_open() const override { return h_ != NULL; }

private:
    struct Funcs
    {
        PFN_FT_Open Open;
        PFN_FT_OpenEx OpenEx;
        PFN_FT_Close Close;
        PFN_FT_ResetDevice ResetDevice;
        PFN_FT_Purge Purge;
        PFN_FT_SetUSBParameters SetUSBParameters;
        PFN_FT_SetChars SetChars;
        PFN_FT_SetTimeouts SetTimeouts;
        PFN_FT_SetLatencyTimer SetLatencyTimer;
        PFN_FT_SetFlowControl SetFlowControl;
        PFN_FT_SetBitMode SetBitMode;
        PFN_FT_Write Write;
        PFN_FT_Read Read;
        PFN_FT_GetQueueStatus GetQueueStatus;
    };

    bool load()
    {
        if (dll_) return true;
        dll_ = LoadLibraryA("ftd2xx.dll");
        if (!dll_)
        {
            log_line("    FT232H: ftd2xx.dll not found (install the FTDI D2XX driver)");
            return false;
        }
#define FT_BIND(name) f_.name = (PFN_FT_##name)GetProcAddress(dll_, "FT_" #name); if (!f_.name) { log_line("    FT232H: FT_" #name " missing in ftd2xx.dll"); return false; }
        FT_BIND(Open) FT_BIND(OpenEx) FT_BIND(Close) FT_BIND(ResetDevice) FT_BIND(Purge) FT_BIND(SetUSBParameters)
        FT_BIND(SetChars) FT_BIND(SetTimeouts) FT_BIND(SetLatencyTimer) FT_BIND(SetFlowControl) FT_BIND(SetBitMode)
        FT_BIND(Write) FT_BIND(Read) FT_BIND(GetQueueStatus)
#undef FT_BIND
        return true;
    }

    HMODULE   dll_;
    FT_HANDLE h_;
    Funcs     f_;
};

FtPortFactory g_factory = NULL;

}  // namespace

FtPort* ft_default_port_factory()
{
    return new D2xxPort();
}

void ft_set_port_factory(FtPortFactory f)
{
    g_factory = f;
}

// ============================================================================
// MPSSE command layer
// ============================================================================

namespace {

// MPSSE opcodes (FTDI AN_108)
const uint8_t kOpDataOutBytesNeg = 0x19;     // clock data bytes out, -ve edge, LSB first
const uint8_t kOpDataInOutBytes = 0x39;      // out on -ve edge, in on +ve edge, LSB first
const uint8_t kOpDataOutBitsNeg = 0x1B;
const uint8_t kOpDataInOutBits = 0x3B;
const uint8_t kOpTmsOut = 0x4B;              // clock data to TMS pin, -ve edge, LSB first
const uint8_t kOpTmsInOut = 0x6B;            // same, TDO read on the +ve edge
const uint8_t kOpSetLow = 0x80;
const uint8_t kOpReadLow = 0x81;
const uint8_t kOpSetHigh = 0x82;
const uint8_t kOpReadHigh = 0x83;
const uint8_t kOpLoopbackOff = 0x85;
const uint8_t kOpSetDivisor = 0x86;
const uint8_t kOpSendImmediate = 0x87;
const uint8_t kOpClkDiv5Off = 0x8A;
const uint8_t kOpThreePhaseOff = 0x8D;
const uint8_t kOpAdaptiveOff = 0x97;
const uint8_t kOpBadCommand = 0xAB;

// idle levels: TCK low, TDI low, TMS high (Test-Logic-Reset when clocked), the rest low; TCK/TDI/TMS are outputs
const uint8_t kLowValueIdle = 0x08;
const uint8_t kLowDirIdle = 0x0B;

}  // namespace

Mpsse::Mpsse(const Config& cfg)
    : cfg_(cfg), port_(NULL), err_(MPSSE_OK), hz_(0), div_(0xFFFF),
      low_val_(kLowValueIdle), low_dir_(kLowDirIdle), high_val_(0), high_dir_(0),
      tx_n_(0), rx_expect_(0), overflow_(false), stat_tx_(0), stat_rx_(0)
{
}

Mpsse::~Mpsse()
{
    close();
}

bool Mpsse::is_open() const
{
    return port_ && port_->is_open();
}

void Mpsse::push(uint8_t b)
{
    if (tx_n_ < kTxMax) tx_[tx_n_++] = b;
    else overflow_ = true;
}

uint32_t Mpsse::want(uint32_t n)
{
    uint32_t off = rx_expect_;
    if (rx_expect_ + n > kRxMax)
    {
        overflow_ = true;
        return kNoRead;
    }
    rx_expect_ += n;
    return off;
}

bool Mpsse::open()
{
    if (is_open()) return true;
    close();
    err_ = MPSSE_OK;
    port_ = g_factory ? g_factory() : ft_default_port_factory();
    if (!port_ || !port_->open(cfg_) || !port_->configure(cfg_) || !init_mpsse())
    {
        if (port_) { port_->close(); delete port_; port_ = NULL; }
        err_ = MPSSE_OPEN_FAILED;
        return false;
    }
    return true;
}

bool Mpsse::init_mpsse()
{
    uint8_t echo[2] = { 0, 0 };
    uint8_t probe = kOpBadCommand;

    // synchronise: an unknown opcode is answered with 0xFA <opcode>
    tx_n_ = 0;
    rx_expect_ = 0;
    overflow_ = false;
    if (!port_->write(&probe, 1)) return false;
    if (port_->read(echo, 2, cfg_.io_timeout_ms) != 2 || echo[0] != 0xFA || echo[1] != kOpBadCommand)
    {
        log_line("    FT232H: MPSSE synchronisation failed (%02X %02X)", echo[0], echo[1]);
        return false;
    }

    low_val_ = kLowValueIdle;
    low_dir_ = kLowDirIdle;
    high_val_ = 0;
    high_dir_ = 0;
    div_ = 0xFFFF;
    hz_ = 0;

    push(kOpClkDiv5Off);          // 60 MHz base clock
    push(kOpAdaptiveOff);
    push(kOpThreePhaseOff);
    push(kOpLoopbackOff);
    push(kOpSetLow);  push(low_val_);  push(low_dir_);
    push(kOpSetHigh); push(high_val_); push(high_dir_);
    return transact();
}

void Mpsse::reset()
{
    if (!port_) return;
    port_->reset();
    if (!port_->configure(cfg_) || !init_mpsse())
        err_ = MPSSE_IO_FAILED;
}

void Mpsse::close()
{
    if (port_)
    {
        port_->close();
        delete port_;
        port_ = NULL;
    }
    tx_n_ = 0;
    rx_expect_ = 0;
}

uint32_t Mpsse::set_clock(uint32_t hz)
{
    uint32_t div;
    uint32_t base = 30000000u;      // TCK = 60 MHz / ((1 + div) * 2)

    if (hz < 458) hz = 458;
    if (hz > base) hz = base;
    div = (base + hz - 1) / hz - 1;     // rounded so that the frequency never exceeds the request
    if (div > 0xFFFF) div = 0xFFFF;
    if (div == div_) return hz_;
    div_ = (uint16_t)div;
    hz_ = base / (div + 1);
    push(kOpSetDivisor);
    push((uint8_t)(div & 0xFF));
    push((uint8_t)(div >> 8));
    return hz_;
}

void Mpsse::push_gpio()
{
    push(kOpSetLow);  push(low_val_);  push(low_dir_);
    push(kOpSetHigh); push(high_val_); push(high_dir_);
}

void Mpsse::set_pin_dir(uint8_t pin, bool output)
{
    if (pin > 15) return;
    if (pin < 8)
    {
        if (output) low_dir_ = (uint8_t)(low_dir_ | (1u << pin)); else low_dir_ = (uint8_t)(low_dir_ & ~(1u << pin));
        push(kOpSetLow); push(low_val_); push(low_dir_);
    }
    else
    {
        uint8_t b = (uint8_t)(pin - 8);
        if (output) high_dir_ = (uint8_t)(high_dir_ | (1u << b)); else high_dir_ = (uint8_t)(high_dir_ & ~(1u << b));
        push(kOpSetHigh); push(high_val_); push(high_dir_);
    }
}

void Mpsse::set_pin_level(uint8_t pin, bool level)
{
    if (pin > 15) return;
    if (pin < 8)
    {
        if (level) low_val_ = (uint8_t)(low_val_ | (1u << pin)); else low_val_ = (uint8_t)(low_val_ & ~(1u << pin));
        push(kOpSetLow); push(low_val_); push(low_dir_);
    }
    else
    {
        uint8_t b = (uint8_t)(pin - 8);
        if (level) high_val_ = (uint8_t)(high_val_ | (1u << b)); else high_val_ = (uint8_t)(high_val_ & ~(1u << b));
        push(kOpSetHigh); push(high_val_); push(high_dir_);
    }
}

bool Mpsse::pin_output_level(uint8_t pin) const
{
    if (pin < 8) return ((low_val_ >> pin) & 1u) != 0;
    if (pin < 16) return ((high_val_ >> (pin - 8)) & 1u) != 0;
    return false;
}

uint32_t Mpsse::queue_read_gpio(bool high_byte)
{
    push(high_byte ? kOpReadHigh : kOpReadLow);
    return want(1);
}

uint32_t Mpsse::queue_tms(uint8_t tms_tdi, unsigned n, bool read)
{
    if (n < 1 || n > 7) n = 7;
    push(read ? kOpTmsInOut : kOpTmsOut);
    push((uint8_t)(n - 1));
    push(tms_tdi);
    return read ? want(1) : kNoRead;
}

uint32_t Mpsse::queue_bytes(const uint8_t* out, uint32_t n, uint8_t fill, bool read)
{
    uint32_t i;

    if (n < 1 || n > 65536u) { overflow_ = true; return kNoRead; }
    push(read ? kOpDataInOutBytes : kOpDataOutBytesNeg);
    push((uint8_t)((n - 1) & 0xFF));
    push((uint8_t)(((n - 1) >> 8) & 0xFF));
    for (i = 0; i < n; ++i) push(out ? out[i] : fill);
    return read ? want(n) : kNoRead;
}

uint32_t Mpsse::queue_bits(uint8_t data, unsigned n, bool read)
{
    if (n < 1 || n > 8) { overflow_ = true; return kNoRead; }
    push(read ? kOpDataInOutBits : kOpDataOutBitsNeg);
    push((uint8_t)(n - 1));
    push(data);
    return read ? want(1) : kNoRead;
}

bool Mpsse::transact()
{
    bool ok = true;

    if (tx_n_ == 0 && rx_expect_ == 0 && !overflow_) return true;
    if (rx_expect_) push(kOpSendImmediate);
    if (overflow_)
    {
        tx_n_ = 0;
        rx_expect_ = 0;
        overflow_ = false;
        err_ = MPSSE_IO_FAILED;
        return false;
    }
    if (!is_open())
    {
        tx_n_ = 0;
        rx_expect_ = 0;
        err_ = MPSSE_OPEN_FAILED;
        return false;
    }

    stat_tx_ += tx_n_;
    if (!port_->write(tx_, tx_n_))
    {
        err_ = MPSSE_IO_FAILED;
        ok = false;
    }
    else if (rx_expect_)
    {
        uint32_t got = port_->read(rx_, rx_expect_, cfg_.io_timeout_ms);
        stat_rx_ += got;
        if (got != rx_expect_)
        {
            err_ = MPSSE_IO_TIMEOUT;
            port_->purge();
            ok = false;
        }
    }
    tx_n_ = 0;
    rx_expect_ = 0;
    return ok;
}

bool Mpsse::flush()
{
    if (tx_n_ == 0 && rx_expect_ == 0) return true;
    return transact();
}

}  // namespace jtagbb
