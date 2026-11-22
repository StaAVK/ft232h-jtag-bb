// jtag_api.cpp - the 28 exports of jtag_bb.dll (ABI of jtag_bb.h) on top of the FT232H layers
//
//   jtag_api -> tap_controller / jtag_shift -> ft232h (MPSSE)      gpio -> ft232h
//
// Behaviour follows the reference DLL (which models the original): tracked TAP state = requested state,
// write_outputs() ignores its argument, the output byte is kept as a shadow, jtag_io_error() reports and clears the last error.
#include <windows.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "driver.h"
#include "ft232h.h"
#include "gpio.h"
#include "jtag_bb.h"
#include "jtag_shift.h"
#include "logging.h"
#include "tap_controller.h"

namespace jtagbb {

namespace {

struct Driver
{
    Config   cfg;
    Mpsse    mpsse;
    Gpio     gpio;
    Tap      tap;
    Shifter  shift;
    uint8_t  div;            // legacy divisor 0..7
    uint16_t base;           // jtag_set_base_address / init port value (kept for compatibility, unused by the FT232H)
    uint8_t  err;            // jtag_io_error
    bool     pins_ready;     // the control pins were initialised after the first successful open

    explicit Driver(const Config& c)
        : cfg(c), mpsse(cfg), gpio(mpsse, cfg), tap(mpsse, cfg.tap_clean, cfg.chunk_bytes), shift(mpsse, tap, cfg), div(7), base(0), err(0), pins_ready(false)
    {
    }
};

Driver*          g_drv = NULL;
CRITICAL_SECTION g_lock;
bool             g_lock_ok = false;
char             g_ini[MAX_PATH + 8];

struct Guard
{
    Guard() { if (g_lock_ok) EnterCriticalSection(&g_lock); }
    ~Guard() { if (g_lock_ok) LeaveCriticalSection(&g_lock); }
};

uint8_t speed_to_div(long speed)
{
    long v = speed;
    if (v > 0) --v;
    if (v > 7) v = 7;
    return (uint8_t)v;       // negative values are not clamped in the original
}

// sends what the call has queued; a failed transfer is reported through jtag_io_error() (5 = timeout)
void commit(Driver& d)
{
    if (!d.mpsse.is_open())
    {
        d.mpsse.flush();         // drops the queue
        return;
    }
    if (!d.mpsse.flush())
    {
        d.err = JTAG_ERR_TIMEOUT;
        log_line("    !! USB transfer failed (error %d), jtag_io_error=5", d.mpsse.error());
        d.mpsse.clear_error();
    }
}

void apply_speed(Driver& d)
{
    if (!d.mpsse.is_open()) return;
    uint32_t hz = d.mpsse.set_clock(d.cfg.tck_hz[d.div & 7]);
    log_line("    TCK = %lu Hz (divisor %u -> requested %lu Hz, MPSSE divisor %u)", (unsigned long)hz, (unsigned)(d.div & 7),
             (unsigned long)d.cfg.tck_hz[d.div & 7], (unsigned)d.mpsse.clock_divisor());
}

const char* mode_name(uint8_t mode) { return mode == 0 ? "(IR)" : "(DR)"; }

}  // namespace

void driver_create(const Config& cfg, const char* ini_path_for_log)
{
    if (!g_lock_ok)
    {
        InitializeCriticalSection(&g_lock);
        g_lock_ok = true;
    }
    Guard g;
    delete g_drv;
    g_drv = new Driver(cfg);
    log_open(g_drv->cfg.log_file, g_drv->cfg.log_append, g_drv->cfg.trace);
    log_line("=== JTAG_BB.DLL (FT232H) loaded; trace format v2; tap_engine=%s; ini=%s ===", g_drv->cfg.tap_clean ? "clean" : "compat", (ini_path_for_log && ini_path_for_log[0]) ? ini_path_for_log : "(none)");
}

void driver_destroy()
{
    if (g_drv)
    {
        Guard g;
        if (g_drv->mpsse.is_open())
        {
            // release the control lines before the pins go high-impedance
            g_drv->gpio.jtag_trst(false);
            g_drv->gpio.write_pin(true, 1);
            g_drv->gpio.write_pin(false, 2);
            g_drv->gpio.disable_oe();
            g_drv->mpsse.flush();
        }
        log_line("=== unloaded; calls=%lu tck=%lu usb_tx=%lu usb_rx=%lu ===", (unsigned long)log_call_count(),
                 (unsigned long)g_drv->tap.tck_total(), (unsigned long)g_drv->mpsse.bytes_written(), (unsigned long)g_drv->mpsse.bytes_read());
        g_drv->mpsse.close();
        delete g_drv;
        g_drv = NULL;
    }
    log_close();
    if (g_lock_ok)
    {
        DeleteCriticalSection(&g_lock);
        g_lock_ok = false;
    }
}

bool driver_exists() { return g_drv != NULL; }
uint32_t driver_usb_bytes_written() { return g_drv ? g_drv->mpsse.bytes_written() : 0; }
uint32_t driver_usb_bytes_read() { return g_drv ? g_drv->mpsse.bytes_read() : 0; }

}  // namespace jtagbb

using namespace jtagbb;

#define DRV(ret)                    \
    Guard guard;                    \
    if (!g_drv) return ret;         \
    Driver& d = *g_drv

#define DRV_VOID()                  \
    Guard guard;                    \
    if (!g_drv) return;             \
    Driver& d = *g_drv

// ============================================================================
// DLL entry
// ============================================================================

BOOL WINAPI DllMain(HINSTANCE instance, DWORD reason, LPVOID reserved)
{
    if (reason == DLL_PROCESS_ATTACH)
    {
        Config cfg;
        DWORD n = GetModuleFileNameA(instance, g_ini, MAX_PATH);
        if (n && n < MAX_PATH)
        {
            DWORD dot = n;
            while (dot > 0 && g_ini[dot - 1] != '.' && g_ini[dot - 1] != '\\') --dot;
            if (dot > 0 && g_ini[dot - 1] == '.') g_ini[dot - 1] = '\0';
            lstrcatA(g_ini, ".ini");
            config_load(cfg, g_ini);
        }
        else
        {
            g_ini[0] = '\0';
            config_defaults(cfg);
        }
        driver_create(cfg, g_ini);
    }
    else if (reason == DLL_PROCESS_DETACH)
    {
        // process termination (reserved != NULL): no USB traffic from the loader lock, the OS releases the device
        if (reserved == NULL)
            driver_destroy();
    }
    return TRUE;
}

// ============================================================================
// exports (ordinals in jtag_bb.def)
// ============================================================================

// 1
void JTAGBB_CALL reset_tap(uint8_t trst, uint8_t end_state)
{
    DRV_VOID();
    log_call("reset_tap(trst=%u, end_state=%u)", trst, end_state);
    // original: jtag_trst(trst); state_move(end_state); jtag_trst(0)
    d.gpio.jtag_trst(trst != 0);
    d.tap.command(end_state, 0);
    d.gpio.jtag_trst(false);
    commit(d);
}

// 2
void JTAGBB_CALL state_move(uint8_t state)
{
    DRV_VOID();
    log_call("state_move(state=%u)", state);
    d.tap.command(state, 0);
    commit(d);
}

// 3
void JTAGBB_CALL state_jump(uint8_t state)
{
    DRV_VOID();
    log_call("state_jump(state=%u)", state);
    log_line("    only the tracked state is overwritten; nothing is sent to the cable");
    d.tap.jump(state);
}

static void log_scan(const char* name, uint8_t mode, uint16_t bits, const uint8_t* tdi, const uint8_t* tdo, bool has_tdi, bool has_tdo,
                     uint8_t end_state)
{
    char t1[400];
    char t2[64];

    t1[0] = '\0';
    t2[0] = '\0';
    if (has_tdi)
    {
        char dump[300];
        format_bytes(dump, sizeof(dump), tdi, Shifter::bytes_of(bits), 48);
        _snprintf(t1, sizeof(t1), ", tdi=0x%08lX %s", (unsigned long)(uintptr_t)tdi, dump);
    }
    if (has_tdo) _snprintf(t2, sizeof(t2), ", tdo=0x%08lX", (unsigned long)(uintptr_t)tdo);
    log_call("%s(mode=%u%s, bits=%u%s%s, end_state=%u)", name, mode, mode_name(mode), (unsigned)bits, t1, t2, end_state);
}

static void scan_result(Driver& d, bool ok)
{
    if (!ok)
    {
        d.err = JTAG_ERR_TIMEOUT;
        d.mpsse.clear_error();
    }
}

// 4
void JTAGBB_CALL scan_out(uint8_t mode, uint16_t bits, const uint8_t* tdi, uint8_t end_state)
{
    DRV_VOID();
    log_scan("scan_out", mode, bits, tdi, NULL, true, false, end_state);
    scan_result(d, d.shift.scan(SCAN_OUT, mode, bits, tdi, NULL, end_state));
}

// 5
void JTAGBB_CALL scan_in(uint8_t mode, uint16_t bits, uint8_t* tdo, uint8_t end_state)
{
    DRV_VOID();
    log_scan("scan_in", mode, bits, NULL, tdo, false, true, end_state);
    scan_result(d, d.shift.scan(SCAN_IN, mode, bits, NULL, tdo, end_state));
}

// 6
void JTAGBB_CALL scan_io(uint8_t mode, uint16_t bits, const uint8_t* tdi, uint8_t* tdo, uint8_t end_state)
{
    DRV_VOID();
    log_scan("scan_io", mode, bits, tdi, tdo, true, true, end_state);
    scan_result(d, d.shift.scan(SCAN_IO, mode, bits, tdi, tdo, end_state));
}

// 7: no-op stub in the original, returns (d & 0xFFFFFF00) | (a & 0xFF)
uint32_t JTAGBB_CALL bdm_shift(uint8_t a, uint16_t b, uint32_t c, uint32_t dd)
{
    uint32_t r = (dd & 0xFFFFFF00UL) | (uint32_t)a;
    Guard guard;
    log_call("bdm_shift(a=%u, b=%u, c=0x%08lX, d=0x%08lX)", a, b, (unsigned long)c, (unsigned long)dd);
    log_line("    no-op in the original (nothing is sent)");
    log_line("    = 0x%08lX", (unsigned long)r);
    return r;
}

// 8
void JTAGBB_CALL init_jtag_controller(uint16_t port, int32_t speed)
{
    DRV_VOID();
    uint32_t base = (port == 1) ? 0x378UL : (port == 2) ? 0x278UL : (port == 3) ? 0x3BCUL : (uint32_t)port;

    log_call("init_jtag_controller(port=%u, speed=%ld)", port, (long)speed);
    d.base = (uint16_t)base;
    log_line("    base address = 0x%04lX  (1 -> 0x378, 2 -> 0x278, 3 -> 0x3BC, else raw; unused by the FT232H)", (unsigned long)base);

    if (!d.mpsse.is_open() && !d.mpsse.open())
    {
        d.err = JTAG_ERR_NO_CABLE;
        d.mpsse.clear_error();
        log_line("    !! FT232H not available: jtag_io_error=1, speed not programmed");
        return;
    }
    d.div = speed_to_div(speed);
    if (!d.pins_ready)
    {
        d.gpio.init_pins();                    // idle levels once; later calls keep the shadow like the original
        d.pins_ready = true;
    }
    apply_speed(d);
    commit(d);
}

// 9
void JTAGBB_CALL release_to_os(void)
{
    Guard guard;
    log_call("release_to_os()");
    MSG msg;
    PeekMessageA(&msg, NULL, 0, 0, PM_NOREMOVE);
}

// 10
void JTAGBB_CALL os_delay(uint16_t milliseconds)
{
    {
        Guard guard;
        log_call("os_delay(milliseconds=%u)", milliseconds);
        if (g_drv) commit(*g_drv);
    }
    Sleep(milliseconds);
}

// 11: the argument is ignored by the original: the current output byte is re-applied
void JTAGBB_CALL write_outputs(uint8_t value)
{
    DRV_VOID();
    log_call("write_outputs(value=0x%02X)", value);
    log_line("    argument ignored by the original: the current shadow byte is re-applied");
    d.gpio.write_outputs();
    commit(d);
}

// 12
void JTAGBB_CALL write_pin(uint8_t assert_pin, uint8_t pin)
{
    DRV_VOID();
    log_call("write_pin(assert=%u, pin=%u)", assert_pin, pin);
    if (pin >= 8) log_line("    pin >= 8: shadow unchanged (8-bit shift in the original)");
    d.gpio.write_pin(assert_pin != 0, pin);
    commit(d);
}

// 13
void JTAGBB_CALL jtag_speed(int32_t speed)
{
    DRV_VOID();
    log_call("jtag_speed(speed=%ld)", (long)speed);
    d.div = speed_to_div(speed);
    log_line("    divisor = 0x%02X  (speed>0: speed-1, clamp 7; negative is not clamped)", d.div);
    apply_speed(d);
    commit(d);
}

// 14
uint8_t JTAGBB_CALL read_inputs(void)
{
    DRV(0);
    uint8_t v;
    log_call("read_inputs()");
    v = d.gpio.read_inputs() | d.cfg.input_or;
    if (!d.gpio.last_read_ok() && d.mpsse.is_open())
    {
        d.err = JTAG_ERR_TIMEOUT;
        d.mpsse.clear_error();
    }
    log_line("    = 0x%02X", v);
    return v;
}

// 15: no-op in the original
void JTAGBB_CALL jtag_discrete_io(uint8_t value)
{
    Guard guard;
    log_call("jtag_discrete_io(value=0x%02X)", value);
    log_line("    no-op in the original");
}

// 16
void JTAGBB_CALL jtag_trst(uint8_t assert_trst)
{
    DRV_VOID();
    log_call("jtag_trst(assert=%u)", assert_trst);
    d.gpio.jtag_trst(assert_trst != 0);
    commit(d);
}

// 17
void JTAGBB_CALL jtag_divisor(uint16_t divisor)
{
    DRV_VOID();
    log_call("jtag_divisor(divisor=%u)", divisor);
    d.div = speed_to_div((long)divisor);
    log_line("    divisor = 0x%02X  (same body as jtag_speed)", d.div);
    apply_speed(d);
    commit(d);
}

// 18
void JTAGBB_CALL jtag_set_base_address(uint16_t base)
{
    DRV_VOID();
    log_call("jtag_set_base_address(base=0x%04X)", base);
    d.base = base;
}

// 19
uint16_t JTAGBB_CALL jtag_get_base_address(void)
{
    DRV(0);
    log_call("jtag_get_base_address()");
    log_line("    = 0x%04X", d.base);
    return d.base;
}

// 20: logging-only stub in the original
void JTAGBB_CALL scan_chain_position(void)
{
    Guard guard;
    log_call("scan_chain_position()");
    log_line("    no-op in the original");
}

// 21
void JTAGBB_CALL jtag_logging_on(void)
{
    Guard guard;
    if (g_drv && !log_enabled())
        log_open(g_drv->cfg.log_file, true, true);
    log_enable(true);
    log_call("jtag_logging_on()");
}

// 22
void JTAGBB_CALL jtag_logging_off(void)
{
    Guard guard;
    log_call("jtag_logging_off()");
    log_enable(false);
}

// 23
void JTAGBB_CALL jtag_driver_configuration(uint32_t flags)
{
    DRV_VOID();
    int i;

    log_call("jtag_driver_configuration(flags=0x%08lX)", (unsigned long)flags);
    for (i = 0; i < 32; ++i)
    {
        bool set = ((flags >> i) & 1UL) != 0;
        switch (i)
        {
        case 0: d.shift.flags.reverse_bytes = set; break;
        case 1: d.shift.flags.swap16 = set; break;
        case 2: d.shift.flags.fill = set ? 0xFF : 0; break;
        case 3: d.shift.flags.alt_table = set; break;
        default:
            if (set) d.err = JTAG_ERR_BAD_CONFIG;
            break;
        }
    }
    log_line("    cfg: reverse_bytes=%u swap16=%u fill=0x%02X alt_table=%u%s", d.shift.flags.reverse_bytes, d.shift.flags.swap16,
             d.shift.flags.fill, d.shift.flags.alt_table, d.err == JTAG_ERR_BAD_CONFIG ? "  io_error=6 (bit >= 4 set)" : "");
}

// 24
void JTAGBB_CALL scan_in_partial(uint8_t mode, uint16_t bits_out, uint16_t start_bit, uint16_t bits_in, const uint8_t* tdi,
                                 uint8_t* tdo, uint8_t run_to_end, uint8_t end_state)
{
    DRV_VOID();
    log_call("scan_in_partial(mode=%u%s, bits_out=%u, start_bit=%u, bits_in=%u, tdi=0x%08lX, tdo=0x%08lX, run_to_end=%u, end_state=%u)", mode,
             mode_name(mode), (unsigned)bits_out, (unsigned)start_bit, (unsigned)bits_in, (unsigned long)(uintptr_t)tdi,
             (unsigned long)(uintptr_t)tdo, run_to_end, end_state);
    scan_result(d, d.shift.scan_partial(mode, bits_out, start_bit, bits_in, tdi, tdo, run_to_end, end_state));
}

// 25: returns the last error code and clears it
uint8_t JTAGBB_CALL jtag_io_error(void)
{
    DRV(0);
    uint8_t r = d.err;
    log_call("jtag_io_error()");
    d.err = 0;
    log_line("    = 0x%02X", r);
    return r;
}

// 26
uint16_t JTAGBB_CALL jtag_driver_version(void)
{
    Guard guard;
    log_call("jtag_driver_version()");
    uint16_t v = g_drv ? g_drv->cfg.driver_version : 1;
    log_line("    = 0x%04X", (unsigned)v);
    return v;
}

// 27
void JTAGBB_CALL scan_only(uint16_t bits, const uint8_t* tdi, uint8_t* tdo)
{
    DRV_VOID();
    log_call("scan_only(bits=%u, tdi=0x%08lX, tdo=0x%08lX)", (unsigned)bits, (unsigned long)(uintptr_t)tdi, (unsigned long)(uintptr_t)tdo);
    scan_result(d, d.shift.scan_only(bits, tdi, tdo));
}

// 28
uint8_t JTAGBB_CALL get_state(void)
{
    DRV(ST_UNKNOWN);
    uint8_t r = d.tap.state();
    log_call("get_state()");
    log_line("    = %u %s", (unsigned)r, api_state_name(r));
    return r;
}
