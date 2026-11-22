// test_main.cpp - unit tests of the FT232H layer of jtag_bb.dll on the software FT232H (no hardware needed)
//
//   test_ft232h.exe [golden.log ...]      the optional arguments are trace logs of the reference DLL that are replayed
//                                         through ft232h-jtag-bb and compared line by line (conformance with the original)
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "../src/config.h"
#include "../src/driver.h"
#include "../src/ft232h.h"
#include "../src/jtag_bb.h"
#include "../src/tap_controller.h"
#include "mock_port.h"

using mock::MockPort;

static int g_checks = 0;
static int g_failed = 0;

#define CHECK(cond)                                                                       \
    do {                                                                                  \
        ++g_checks;                                                                       \
        if (!(cond)) { ++g_failed; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
    } while (0)

#define CHECK_EQ(a, b)                                                                    \
    do {                                                                                  \
        ++g_checks;                                                                       \
        long long va_ = (long long)(a), vb_ = (long long)(b);                             \
        if (va_ != vb_) { ++g_failed; printf("  FAIL %s:%d: %s == %s (%lld vs %lld)\n", __FILE__, __LINE__, #a, #b, va_, vb_); } \
    } while (0)

// ---------------------------------------------------------------------------------------------
// fixture
// ---------------------------------------------------------------------------------------------

static jtagbb::Config default_cfg()
{
    jtagbb::Config c;
    jtagbb::config_defaults(c);
    c.trace = false;
    return c;
}

static void setup(const jtagbb::Config& cfg, int nodes = 1)
{
    if (jtagbb::driver_exists()) jtagbb::driver_destroy();
    MockPort::fail_open = false;
    MockPort::fail_sync = false;
    MockPort::swallow_reads = false;
    MockPort::idcode_nodes = nodes;
    MockPort::idcode = 0x10250001u;
    MockPort::last = NULL;
    jtagbb::ft_set_port_factory(MockPort::factory);
    jtagbb::driver_create(cfg, "");
}

static void teardown()
{
    if (jtagbb::driver_exists()) jtagbb::driver_destroy();
    jtagbb::ft_set_port_factory(NULL);
}

static bool contains(const std::vector<uint8_t>& hay, const uint8_t* needle, size_t n)
{
    if (hay.size() < n) return false;
    for (size_t i = 0; i + n <= hay.size(); ++i)
        if (memcmp(&hay[i], needle, n) == 0) return true;
    return false;
}

static size_t count_of(const std::vector<uint8_t>& hay, const uint8_t* needle, size_t n)
{
    size_t c = 0;
    for (size_t i = 0; i + n <= hay.size(); ++i)
        if (memcmp(&hay[i], needle, n) == 0) ++c;
    return c;
}

// ---------------------------------------------------------------------------------------------
// transport and MPSSE initialisation
// ---------------------------------------------------------------------------------------------

static void test_open_and_init()
{
    printf("test_open_and_init\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;

    CHECK(p != NULL);
    CHECK_EQ(p->opens, 1);
    CHECK_EQ(p->configures, 1);
    CHECK_EQ(jtag_io_error(), 0);
    // JTAG pins: TCK(0), TDI(1), TMS(3) outputs, TDO(2) input; control pins: TRST# 4, SDBREQ# 5 outputs, SDBRDY 6 input
    CHECK_EQ(p->low_dir, 0x3B);
    // idle levels: TCK low, TMS high, TRST# and SDBREQ# released (high)
    CHECK_EQ(p->low_val, 0x38);
    // ACBUS: SYS_RST# (C0, active high) released = low, OE (C1, active high) enabled = high
    CHECK_EQ(p->high_dir, 0x03);
    CHECK_EQ(p->high_val, 0x02);
    const uint8_t init_cmds[] = { 0x8A, 0x97, 0x8D, 0x85 };
    CHECK(contains(p->written, init_cmds, sizeof(init_cmds)));
    CHECK_EQ(p->divisor, 29);          // 1 MHz: 30 MHz / (29 + 1)

    // a second init does not reopen the chip and keeps the pins
    write_pin(0, 1);                   // SDBREQ# asserted
    init_jtag_controller(1, 1);
    CHECK_EQ(p->opens, 1);
    CHECK_EQ(p->low_val & 0x20, 0);
    teardown();
}

static void test_open_failure()
{
    printf("test_open_failure\n");
    setup(default_cfg());
    MockPort::fail_open = true;
    init_jtag_controller(1, 1);
    CHECK_EQ(jtag_io_error(), JTAG_ERR_NO_CABLE);
    CHECK_EQ(jtag_io_error(), 0);                       // read-and-clear
    // the driver stays usable: nothing is sent, nothing crashes, the tracked state still moves
    state_move(0);
    uint8_t tdo[4] = { 0xAA, 0xAA, 0xAA, 0xAA };
    uint8_t tdi[4] = { 0, 0, 0, 0 };
    scan_io(1, 32, tdi, tdo, 1);
    CHECK_EQ(read_inputs(), 0);
    teardown();

    setup(default_cfg());
    MockPort::fail_sync = true;
    init_jtag_controller(1, 1);
    CHECK_EQ(jtag_io_error(), JTAG_ERR_NO_CABLE);       // MPSSE did not answer
    teardown();
}

static void test_io_timeout()
{
    printf("test_io_timeout\n");
    jtagbb::Config c = default_cfg();
    c.io_timeout_ms = 20;
    setup(c);
    init_jtag_controller(1, 1);
    CHECK_EQ(jtag_io_error(), 0);
    MockPort::swallow_reads = true;
    CHECK_EQ(read_inputs(), 0);
    CHECK_EQ(jtag_io_error(), JTAG_ERR_TIMEOUT);
    MockPort::swallow_reads = false;
    teardown();
}

// ---------------------------------------------------------------------------------------------
// speed mapping
// ---------------------------------------------------------------------------------------------

static void test_speed()
{
    printf("test_speed\n");
    jtagbb::Config c = default_cfg();
    c.tck_hz[0] = 6000000;
    c.tck_hz[7] = 7812;
    setup(c);
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;
    CHECK_EQ(p->divisor, 4);                // 6 MHz: 30 MHz / 6 - 1... = 4

    jtag_speed(8);                          // 8 -> legacy divisor 7
    CHECK_EQ(p->divisor, 3840);             // 30 MHz / 3841 = 7810 Hz <= 7812 Hz
    jtag_speed(100);                        // > 8 clamps to 7
    CHECK_EQ(p->divisor, 3840);
    jtag_speed(0);                          // <= 0 -> 0
    CHECK_EQ(p->divisor, 4);
    jtag_speed(1);
    CHECK_EQ(p->divisor, 4);
    jtag_divisor(3);                        // same mapping as jtag_speed (3 -> divisor 2)
    CHECK_EQ(p->divisor, 119);              // divisor 2 -> 250 kHz: 30 MHz / 250 kHz - 1
    teardown();
}

// ---------------------------------------------------------------------------------------------
// TAP navigation: TMS command bytes from the original table
// ---------------------------------------------------------------------------------------------

static void test_tap_commands()
{
    printf("test_tap_commands\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;
    p->written.clear();

    CHECK_EQ(get_state(), JTAG_STATE_UNKNOWN);
    state_move(0);                                          // from UNKNOWN: always 0x3F
    const uint8_t c3f[] = { 0x4B, 0x06, 0x3F };
    CHECK(contains(p->written, c3f, 3));
    CHECK_EQ(get_state(), JTAG_STATE_TEST_LOGIC_RESET);

    p->written.clear();
    state_move(1);                                          // TLR -> RTI = 0x00
    const uint8_t c00[] = { 0x4B, 0x06, 0x00 };
    CHECK(contains(p->written, c00, 3));
    CHECK_EQ(p->tap_state(), 1);                            // RTI

    p->written.clear();
    state_move(0);                                          // RTI -> TLR = 0x7F
    const uint8_t c7f[] = { 0x4B, 0x06, 0x7F };
    CHECK(contains(p->written, c7f, 3));
    CHECK_EQ(p->tap_state(), 0);

    // start-up sequence of the Macraigor DLLs 6 -> 0 -> 1 from RTI: 0x8B, 0x3F, 0x00
    state_move(1);
    state_jump(6);                                          // only the tracked state changes
    p->written.clear();
    CHECK_EQ(get_state(), 6);
    state_move(6);                                          // tracked 6 -> 6: 0x3F
    state_move(0);
    state_move(1);
    CHECK(count_of(p->written, c3f, 3) == 2);
    CHECK(contains(p->written, c00, 3));
    teardown();
}

static void test_reset_tap_and_trst()
{
    printf("test_reset_tap_and_trst\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;

    reset_tap(1, 1);                                         // TRST asserted during the move, released afterwards
    CHECK_EQ(p->low_val & 0x10, 0x10);                       // TRST# high again
    CHECK_EQ(get_state(), JTAG_STATE_RUN_TEST_IDLE);
    jtag_trst(1);
    CHECK_EQ(p->low_val & 0x10, 0);                          // active low
    jtag_trst(0);
    CHECK_EQ(p->low_val & 0x10, 0x10);
    teardown();
}

// ---------------------------------------------------------------------------------------------
// scans against the modelled chain
// ---------------------------------------------------------------------------------------------

static void test_scan_idcode()
{
    printf("test_scan_idcode\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    reset_tap(0, 1);

    uint8_t ir[1] = { 0x02 };
    uint8_t tdo_ir[1] = { 0xFF };
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);
    CHECK_EQ(tdo_ir[0] & 0x1F, 0x01);                       // IR capture ...00001
    CHECK_EQ(MockPort::last->ir(0), 0x02);
    CHECK_EQ(MockPort::last->tap_state(), 1);

    uint8_t zeros[4] = { 0, 0, 0, 0 };
    uint8_t id[4] = { 0, 0, 0, 0 };
    scan_io(1, 32, zeros, id, 1);
    CHECK_EQ(id[0], 0x01);
    CHECK_EQ(id[1], 0x00);
    CHECK_EQ(id[2], 0x25);
    CHECK_EQ(id[3], 0x10);

    // 39 bits (7 BYPASS bits in front of an IDCODE is a chain of 8; here: one node, so the tail is the zero TDI)
    uint8_t d39[5] = { 0, 0, 0, 0, 0 }, t39[5] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);
    scan_io(1, 39, d39, t39, 1);
    CHECK_EQ(t39[0], 0x01);
    CHECK_EQ(t39[2], 0x25);
    CHECK_EQ(t39[3], 0x10);
    CHECK_EQ(t39[4] & 0x7F, 0);
    teardown();
}

static void test_scan_chain_length()
{
    printf("test_scan_chain_length\n");
    setup(default_cfg(), 3);
    init_jtag_controller(1, 1);
    reset_tap(0, 1);

    uint8_t ir[5] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, tdo_ir[5] = { 0 };
    state_move(0);
    scan_io(0, 40, ir, tdo_ir, 1);
    CHECK_EQ(tdo_ir[0], 0x21);                              // 3 x 00001 then the filler bits
    CHECK_EQ(tdo_ir[1], 0x84);
    CHECK_EQ(tdo_ir[2], 0xFF);                              // beyond the three IR registers the TDI ones come out

    uint8_t z = 0, o = 0xFF, t = 0xAA;
    scan_io(1, 8, &z, &t, 1);
    CHECK_EQ(t, 0x00);
    scan_io(1, 8, &o, &t, 1);
    CHECK_EQ(t, 0xF8);                                      // three zero bits = three nodes
    teardown();
}

static void test_scan_out_in_only()
{
    printf("test_scan_out_in_only\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    reset_tap(0, 1);
    uint8_t ir[1] = { 0x02 }, tdo_ir[1];
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);

    uint8_t id[4] = { 0 };
    scan_in(1, 32, id, 1);                                  // TDI = filler 0x00
    CHECK_EQ(id[2], 0x25);

    uint8_t junk[2] = { 0x12, 0x34 };
    scan_out(1, 16, junk, 1);                               // no read-back
    CHECK_EQ(MockPort::last->tap_state(), 1);

    jtag_driver_configuration(0x04);                        // filler 0xFF
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);
    uint8_t id2[4] = { 0 };
    scan_in(1, 32, id2, 1);
    CHECK_EQ(id2[3], 0x10);
    CHECK_EQ(jtag_io_error(), 0);
    jtag_driver_configuration(0x10);                        // bit >= 4: error 6
    CHECK_EQ(jtag_io_error(), JTAG_ERR_BAD_CONFIG);
    teardown();
}

static void test_scan_partial()
{
    printf("test_scan_partial\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    reset_tap(0, 1);
    uint8_t ir[1] = { 0x02 }, tdo_ir[1];
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);

    uint8_t zeros[5] = { 0 };
    uint8_t out[5] = { 0, 0, 0, 0, 0 };
    scan_in_partial(1, 40, 0, 32, zeros, out, 0, 1);        // stop after the 4 wanted bytes
    CHECK_EQ(out[0], 0x01);
    CHECK_EQ(out[2], 0x25);
    CHECK_EQ(out[3], 0x10);
    CHECK_EQ(MockPort::last->tap_state(), 1);               // back in Run-Test/Idle through the end command

    // window in the middle: bytes outside are 0xCC
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);
    uint8_t out2[5] = { 0 };
    scan_in_partial(1, 40, 8, 16, zeros, out2, 1, 1);       // wanted: bits 8..23 = bytes 1..2
    CHECK_EQ(out2[0], 0xCC);
    CHECK_EQ(out2[1], 0x00);
    CHECK_EQ(out2[2], 0x25);
    teardown();
}

static void test_scan_large_chunks()
{
    printf("test_scan_large_chunks\n");
    jtagbb::Config c = default_cfg();
    c.chunk_bytes = 256;                                     // force several USB transactions
    setup(c);
    init_jtag_controller(1, 1);
    reset_tap(0, 1);
    uint8_t ir[1] = { 0x1F }, tdo_ir[1];
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);                            // BYPASS: TDO is TDI delayed by one bit

    const unsigned bits = 20001;
    const unsigned nbytes = (bits + 7) / 8;
    std::vector<uint8_t> tdi(nbytes), tdo(nbytes);
    for (unsigned i = 0; i < nbytes; ++i) tdi[i] = (uint8_t)(i * 37 + 11);
    scan_io(1, (uint16_t)bits, tdi.data(), tdo.data(), 1);

    bool same = true;
    for (unsigned b = 0; b < bits; ++b)
    {
        int expect = (b == 0) ? 0 : ((tdi[(b - 1) >> 3] >> ((b - 1) & 7)) & 1);
        int got = (tdo[b >> 3] >> (b & 7)) & 1;
        if (expect != got) { same = false; break; }
    }
    CHECK(same);
    CHECK_EQ(jtag_io_error(), 0);
    teardown();
}

static void test_scan_only_stays_in_state()
{
    printf("test_scan_only_stays_in_state\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    reset_tap(0, 1);
    uint8_t ir[1] = { 0x1F }, tdo_ir[1];
    state_move(0);
    scan_out(0, 5, ir, 1);
    // enter Shift-DR by hand, clock bits without leaving the state
    state_move(4);
    uint8_t d[2] = { 0xFF, 0x01 }, t[2] = { 0 };
    scan_only(12, d, t);
    CHECK_EQ(MockPort::last->tap_state(), 4);                // still Shift-DR
    CHECK_EQ(get_state(), JTAG_STATE_SHIFT_DR);
    (void)tdo_ir;
    teardown();
}

static void test_byte_order_config()
{
    printf("test_byte_order_config\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    reset_tap(0, 1);
    uint8_t ir[1] = { 0x1F }, tdo_ir[1];
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);
    jtag_driver_configuration(0x03);                         // reverse bytes + swap16: what Template.dll selects

    uint8_t tdi[4] = { 0x11, 0x22, 0x33, 0x44 }, tdo[4] = { 0 };
    MockPort::last->written.clear();
    scan_io(1, 32, tdi, tdo, 1);
    // wire order of the original for cfg 3: words swapped, then read backwards -> 33 44 11 22; the last byte goes as 7 + 1 bits
    const uint8_t expect_wire[] = { 0x39, 0x02, 0x00, 0x33, 0x44, 0x11, 0x3B, 0x06, 0x22 };
    CHECK(contains(MockPort::last->written, expect_wire, sizeof(expect_wire)));
    CHECK_EQ(jtag_io_error(), 0);
    teardown();
}

// ---------------------------------------------------------------------------------------------
// GPIO
// ---------------------------------------------------------------------------------------------

static void test_gpio()
{
    printf("test_gpio\n");
    setup(default_cfg());
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;

    // SDBREQ# (ADBUS5): write_pin(0,1) = asserted = low, write_pin(1,1) = released = high
    CHECK_EQ(p->low_val & 0x20, 0x20);
    write_pin(0, 1);
    CHECK_EQ(p->low_val & 0x20, 0);
    write_pin(1, 1);
    CHECK_EQ(p->low_val & 0x20, 0x20);

    // SYS_RST# (ACBUS0, active high): write_pin(1,2) = asserted = high
    write_pin(1, 2);
    CHECK_EQ(p->high_val & 0x01, 0x01);
    write_pin(0, 2);
    CHECK_EQ(p->high_val & 0x01, 0);

    // TRST# through write_pin(x, 7) and write_outputs (re-applies the byte, ignores its argument)
    write_pin(1, 7);
    CHECK_EQ(p->low_val & 0x10, 0);
    write_outputs(0xFF);
    CHECK_EQ(p->low_val & 0x10, 0);
    write_pin(0, 7);
    CHECK_EQ(p->low_val & 0x10, 0x10);

    // pin >= 8 and unmapped pins change nothing
    uint8_t before = p->low_val;
    write_pin(1, 9);
    write_pin(1, 3);
    CHECK_EQ(p->low_val, before);

    // SDBRDY (ADBUS6) is an input; read_inputs bit 1
    CHECK_EQ(p->low_dir & 0x40, 0);
    p->low_in = 0x00;
    CHECK_EQ(read_inputs(), 0x00);
    p->low_in = 0x40;
    CHECK_EQ(read_inputs(), 0x02);
    teardown();
}

static void test_gpio_oe()
{
    printf("test_gpio_oe\n");
    // OE not used: the OE pin (C1) stays untouched
    jtagbb::Config c = default_cfg();
    c.pin_oe = jtagbb::kPinNone;
    setup(c);
    init_jtag_controller(1, 1);
    CHECK_EQ(MockPort::last->high_dir & 0x02, 0);
    teardown();

    // default: OE on C1, active high: output and high after init
    c = default_cfg();
    setup(c);
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;
    CHECK_EQ(p->high_dir & 0x02, 0x02);
    CHECK_EQ(p->high_val & 0x02, 0x02);
    teardown();

    // OE active low: output and low after init
    c.oe_active_high = false;
    setup(c);
    init_jtag_controller(1, 1);
    p = MockPort::last;
    CHECK_EQ(p->high_dir & 0x02, 0x02);
    CHECK_EQ(p->high_val & 0x02, 0);
    teardown();
}

static void test_gpio_polarity_and_pins()
{
    printf("test_gpio_polarity_and_pins\n");
    jtagbb::Config c = default_cfg();
    c.dbreq_active_low = false;
    c.dbrdy_active_high = false;
    c.pin_oe = jtagbb::kPinNone;
    c.pin_dbreq = 9;           // ACBUS1
    c.pin_dbrdy = 10;          // ACBUS2 (input)
    setup(c);
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;
    write_pin(0, 1);                                  // asserted, active high -> ACBUS1 high
    CHECK_EQ(p->high_val & 0x02, 0x02);
    write_pin(1, 1);
    CHECK_EQ(p->high_val & 0x02, 0);
    CHECK_EQ(p->high_dir & 0x02, 0x02);               // output
    CHECK_EQ(p->high_dir & 0x04, 0);                  // input
    p->high_in = 0x00;                                // active low: level 0 = DBRDY seen
    CHECK_EQ(read_inputs(), 0x02);
    p->high_in = 0x04;
    CHECK_EQ(read_inputs(), 0x00);
    teardown();
}

// ---------------------------------------------------------------------------------------------
// the rest of the ABI
// ---------------------------------------------------------------------------------------------

static void test_misc_exports()
{
    printf("test_misc_exports\n");
    setup(default_cfg());
    init_jtag_controller(3, 1);
    CHECK_EQ(jtag_get_base_address(), 0x3BC);
    jtag_set_base_address(0x278);
    CHECK_EQ(jtag_get_base_address(), 0x278);
    CHECK_EQ(jtag_driver_version(), 1);
    CHECK_EQ(bdm_shift(0x12, 0, 0, 0xAABBCCDDu), 0xAABBCC12u);
    jtag_discrete_io(5);
    scan_chain_position();
    release_to_os();
    os_delay(1);
    jtag_logging_on();
    jtag_logging_off();
    state_jump(4);
    CHECK_EQ(get_state(), 4);
    teardown();
}

// ---------------------------------------------------------------------------------------------
// conformance: replay a golden trace of the reference DLL
// ---------------------------------------------------------------------------------------------

static std::vector<std::string> read_lines(const char* path)
{
    std::vector<std::string> v;
    FILE* f = fopen(path, "rb");
    if (!f) return v;
    char buf[4096];
    while (fgets(buf, sizeof(buf), f))
    {
        size_t n = strlen(buf);
        while (n && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) buf[--n] = '\0';
        v.push_back(buf);
    }
    fclose(f);
    return v;
}

static bool starts_with(const std::string& s, const char* p)
{
    return s.compare(0, strlen(p), p) == 0;
}

// the lines that describe what happens on the TAP: identical in the reference trace and in this library's trace
static std::vector<std::string> tap_lines(const std::vector<std::string>& all)
{
    std::vector<std::string> r;
    for (size_t i = 0; i < all.size(); ++i)
    {
        const std::string& l = all[i];
        if (starts_with(l, "    STATE") || starts_with(l, "    CMD") || starts_with(l, "    DATA") || starts_with(l, "    BURST") ||
            starts_with(l, "    WIRE") || starts_with(l, "    !! physical"))
            r.push_back(l);
        else if (starts_with(l, "    TDO"))
        {
            size_t e = l.find(']');
            r.push_back(e == std::string::npos ? l : l.substr(0, e + 1));
        }
    }
    return r;
}

static unsigned long long arg_num(const std::string& s, const char* key)
{
    size_t p = s.find(key);
    if (p == std::string::npos) return 0;
    return strtoull(s.c_str() + p + strlen(key), NULL, 0);
}

static void replay(const std::vector<std::string>& golden, const char* log_path, bool clean = false)
{
    jtagbb::Config c = default_cfg();
    c.tap_clean = clean;
    c.trace = true;
    c.log_append = false;
    strncpy(c.log_file, log_path, sizeof(c.log_file) - 1);
    setup(c, 1);

    for (size_t i = 0; i < golden.size(); ++i)
    {
        const std::string& l = golden[i];
        if (!starts_with(l, "###")) continue;
        size_t sp = l.find(' ');
        size_t par = l.find('(');
        if (sp == std::string::npos || par == std::string::npos) continue;
        std::string name = l.substr(sp + 1, par - sp - 1);
        std::string args = l.substr(par + 1);

        if (name == "init_jtag_controller") init_jtag_controller((uint16_t)arg_num(args, "port="), (int32_t)arg_num(args, "speed="));
        else if (name == "reset_tap") reset_tap((uint8_t)arg_num(args, "trst="), (uint8_t)arg_num(args, "end_state="));
        else if (name == "jtag_speed") jtag_speed((int32_t)arg_num(args, "speed="));
        else if (name == "state_move") state_move((uint8_t)arg_num(args, "state="));
        else if (name == "write_pin") write_pin((uint8_t)arg_num(args, "assert="), (uint8_t)arg_num(args, "pin="));
        else if (name == "read_inputs") read_inputs();
        else if (name == "scan_io")
        {
            uint8_t mode = (uint8_t)arg_num(args, "mode=");
            uint16_t bits = (uint16_t)arg_num(args, "bits=");
            uint8_t end_state = (uint8_t)arg_num(args, "end_state=");
            uint8_t tdi[1024] = { 0 }, tdo[1024] = { 0 };
            size_t b0 = args.find('[');
            size_t b1 = args.find(']', b0);
            if (b0 != std::string::npos && b1 != std::string::npos)
            {
                std::string hex = args.substr(b0 + 1, b1 - b0 - 1);
                size_t k = 0;
                const char* s = hex.c_str();
                while (*s && k < sizeof(tdi))
                {
                    char* e;
                    unsigned long v = strtoul(s, &e, 16);
                    if (e == s) break;
                    tdi[k++] = (uint8_t)v;
                    s = e;
                }
            }
            scan_io(mode, bits, tdi, tdo, end_state);
        }
    }
    teardown();
}

static void test_conformance(const char* golden_path)
{
    printf("test_conformance: %s\n", golden_path);
    std::vector<std::string> golden = read_lines(golden_path);
    CHECK(!golden.empty());
    if (golden.empty()) return;

    replay(golden, "conformance_run.log");
    std::vector<std::string> ours = read_lines("conformance_run.log");
    std::vector<std::string> a = tap_lines(golden);
    std::vector<std::string> b = tap_lines(ours);

    printf("  golden: %zu TAP lines, this library: %zu\n", a.size(), b.size());
    CHECK_EQ(a.size(), b.size());
    size_t n = a.size() < b.size() ? a.size() : b.size();
    size_t bad = 0;
    for (size_t i = 0; i < n; ++i)
    {
        if (a[i] != b[i])
        {
            if (++bad <= 5) printf("  MISMATCH %zu:\n    golden: %s\n    ours:   %s\n", i, a[i].c_str(), b[i].c_str());
        }
    }
    CHECK_EQ(bad, 0);
}


// ---------------------------------------------------------------------------------------------
// clean 16-state engine (TapController, ini: tap_engine=clean)
// ---------------------------------------------------------------------------------------------

namespace {

struct EngineFixture
{
    jtagbb::Config cfg;
    jtagbb::Mpsse* m;
    jtagbb::TapController* tc;

    EngineFixture(unsigned chunk = 4096, int nodes = 1)
    {
        if (jtagbb::driver_exists()) jtagbb::driver_destroy();
        cfg = default_cfg();
        cfg.chunk_bytes = chunk;
        MockPort::fail_open = false;
        MockPort::fail_sync = false;
        MockPort::swallow_reads = false;
        MockPort::idcode_nodes = nodes;
        MockPort::idcode = 0x10250001u;
        jtagbb::ft_set_port_factory(MockPort::factory);
        m = new jtagbb::Mpsse(cfg);
        m->open();
        tc = new jtagbb::TapController(*m, chunk);
    }
    ~EngineFixture()
    {
        delete tc;
        delete m;
        jtagbb::ft_set_port_factory(NULL);
    }
    MockPort* port() { return MockPort::last; }
};

}  // namespace

static void test_engine_paths()
{
    printf("test_engine_paths\n");
    unsigned longest = 0;
    for (int a = 0; a < 16; ++a)
    {
        for (int b = 0; b < 16; ++b)
        {
            EngineFixture f;
            f.tc->reset();
            f.tc->moveTo(a);
            f.m->flush();
            CHECK_EQ(f.port()->tap_state(), a);

            size_t before = f.port()->tms_log.size();
            uint32_t tms = 0;
            unsigned n = jtagbb::TapController::path(a, b, &tms);
            f.tc->moveTo(b);
            f.m->flush();
            CHECK_EQ(f.port()->tap_state(), b);
            CHECK_EQ(f.port()->tms_log.size() - before, n);          // exactly the shortest path
            for (unsigned i = 0; i < n && i < 32; ++i)
                if (f.port()->tms_log[before + i] != ((tms >> i) & 1)) { CHECK(false); break; }
            CHECK_EQ(f.tc->state(), b);
            if (n > longest) longest = n;
        }
    }
    CHECK(longest <= 8);
    printf("  longest shortest path: %u clocks\n", longest);
}

static void test_engine_example_sequence()
{
    printf("test_engine_example_sequence\n");
    EngineFixture f;
    // RESET -> IDLE -> SELECT_DR -> CAPTURE_DR -> SHIFT_DR -> EXIT1_DR -> UPDATE_DR
    const int seq[] = { jtagbb::PH_RTI, jtagbb::PH_SEL_DR, jtagbb::PH_CAP_DR, jtagbb::PH_SHIFT_DR, jtagbb::PH_EXIT1_DR, jtagbb::PH_UPD_DR };
    const int tms[] = { 0, 1, 0, 0, 1, 1 };

    f.tc->reset();
    f.m->flush();
    CHECK_EQ(f.port()->tap_state(), jtagbb::PH_TLR);
    for (int i = 0; i < 6; ++i)
    {
        size_t before = f.port()->tms_log.size();
        f.tc->moveTo(seq[i]);
        f.m->flush();
        CHECK_EQ(f.port()->tap_state(), seq[i]);
        CHECK_EQ(f.port()->tms_log.size() - before, 1);
        CHECK_EQ(f.port()->tms_log.back(), tms[i]);
    }
    CHECK_EQ(f.tc->moveTo(jtagbb::PH_UPD_DR), jtagbb::kNoRead);       // already there: no clocks
}

static void test_engine_blocks_of_seven()
{
    printf("test_engine_blocks_of_seven\n");
    EngineFixture f;
    f.m->flush();
    f.port()->written.clear();
    f.tc->clockTms(0xFFFFFu, 20, 0);                                  // 20 clocks of TMS = 1
    f.m->flush();
    const uint8_t expect[] = { 0x4B, 0x06, 0x7F, 0x4B, 0x06, 0x7F, 0x4B, 0x05, 0x3F };
    CHECK(contains(f.port()->written, expect, sizeof(expect)));
    CHECK_EQ(f.port()->tap_state(), jtagbb::PH_TLR);
    CHECK_EQ(f.tc->state(), jtagbb::PH_TLR);

    // an alternating pattern, TDI level in bit 7 of every block
    f.port()->written.clear();
    f.tc->clockTms(0x15555u, 17, 1);
    f.m->flush();
    const uint8_t expect2[] = { 0x4B, 0x06, 0xD5, 0x4B, 0x06, 0xAA, 0x4B, 0x02, 0x85 };
    CHECK(contains(f.port()->written, expect2, sizeof(expect2)));
}

static void test_engine_shift()
{
    printf("test_engine_shift\n");
    {
        EngineFixture f;
        f.tc->reset();
        uint8_t ir[1] = { 0x02 }, tdo_ir[1] = { 0 };
        CHECK(f.tc->shift(true, 5, ir, tdo_ir, jtagbb::PH_RTI, 0));
        CHECK_EQ(tdo_ir[0] & 0x1F, 0x01);
        CHECK_EQ(f.port()->tap_state(), jtagbb::PH_RTI);
        CHECK_EQ(f.port()->ir(0), 0x02);
        uint8_t zeros[4] = { 0 }, id[4] = { 0 };
        CHECK(f.tc->shift(false, 32, zeros, id, jtagbb::PH_RTI, 0));
        CHECK(id[0] == 0x01 && id[1] == 0x00 && id[2] == 0x25 && id[3] == 0x10);
        CHECK_EQ(f.port()->tap_state(), jtagbb::PH_RTI);
        CHECK_EQ(f.tc->state(), jtagbb::PH_RTI);
    }
    // BYPASS: TDO is TDI delayed by one bit, for odd and large lengths; end states other than Run-Test/Idle
    const unsigned lens[] = { 1, 2, 7, 8, 9, 15, 16, 17, 39, 64, 1000, 20001 };
    const int ends[] = { jtagbb::PH_RTI, jtagbb::PH_PAUSE_DR, jtagbb::PH_TLR };
    for (unsigned li = 0; li < sizeof(lens) / sizeof(lens[0]); ++li)
    {
        for (unsigned ei = 0; ei < 3; ++ei)
        {
            EngineFixture f(256);
            unsigned bits = lens[li];
            unsigned nbytes = (bits + 7) / 8;
            std::vector<uint8_t> tdi(nbytes), tdo(nbytes);
            for (unsigned i = 0; i < nbytes; ++i) tdi[i] = (uint8_t)(i * 91 + 7);
            f.tc->reset();
            uint8_t ir1[1] = { 0x1F }, t[1];
            f.tc->shift(true, 5, ir1, t, jtagbb::PH_RTI, 0);
            CHECK(f.tc->shift(false, bits, tdi.data(), tdo.data(), ends[ei], 0));
            CHECK_EQ(f.port()->tap_state(), ends[ei]);
            bool same = true;
            for (unsigned b = 0; b < bits; ++b)
            {
                int expect = (b == 0) ? 0 : ((tdi[(b - 1) >> 3] >> ((b - 1) & 7)) & 1);
                int got = (tdo[b >> 3] >> (b & 7)) & 1;
                if (expect != got) { same = false; break; }
            }
            CHECK(same);
        }
    }
    // end_state == the Shift state: shifting continues in the next call
    {
        EngineFixture f;
        f.tc->reset();
        uint8_t ir1[1] = { 0x1F }, t[1];
        f.tc->shift(true, 5, ir1, t, jtagbb::PH_RTI, 0);
        uint8_t a[2] = { 0xA5, 0x0F }, b[2] = { 0x3C, 0xFF }, ta[2] = { 0 }, tb[2] = { 0 };
        CHECK(f.tc->shift(false, 12, a, ta, jtagbb::PH_SHIFT_DR, 0));
        CHECK_EQ(f.port()->tap_state(), jtagbb::PH_SHIFT_DR);
        CHECK(f.tc->shift(false, 12, b, tb, jtagbb::PH_RTI, 0));
        CHECK_EQ(f.port()->tap_state(), jtagbb::PH_RTI);
        // bit 0 of the second chunk is the last bit of the first one (BYPASS delay of one bit)
        CHECK_EQ(tb[0] & 1, (a[1] >> 3) & 1);
        CHECK_EQ(ta[0] & 1, 0);
    }
}

// the exported API with tap_engine=clean
static void test_clean_api()
{
    printf("test_clean_api\n");
    jtagbb::Config c = default_cfg();
    c.tap_clean = true;
    setup(c);
    init_jtag_controller(1, 1);
    MockPort* p = MockPort::last;

    // start-up sequence of the Macraigor DLLs: 6 -> 0 -> 1: state 6 has no TAP state (nothing clocked), then a real reset and Run-Test/Idle
    reset_tap(0, 1);
    CHECK_EQ(p->tap_state(), jtagbb::PH_RTI);
    CHECK_EQ(get_state(), JTAG_STATE_RUN_TEST_IDLE);
    state_move(6);
    CHECK_EQ(get_state(), 6);
    state_move(0);
    CHECK_EQ(p->tap_state(), jtagbb::PH_TLR);                         // the tracked state is the real state
    state_move(1);
    CHECK_EQ(p->tap_state(), jtagbb::PH_RTI);

    uint8_t ir[1] = { 0x02 }, tdo_ir[1] = { 0xFF };
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);
    CHECK_EQ(tdo_ir[0] & 0x1F, 0x01);
    CHECK_EQ(p->tap_state(), jtagbb::PH_RTI);
    uint8_t zeros[4] = { 0 }, id[4] = { 0 };
    scan_io(1, 32, zeros, id, 1);
    CHECK(id[0] == 0x01 && id[2] == 0x25 && id[3] == 0x10);
    CHECK_EQ(get_state(), JTAG_STATE_RUN_TEST_IDLE);

    // every requested state is really reached
    for (int st = 0; st < 6; ++st)
    {
        state_move((uint8_t)st);
        CHECK_EQ(jtagbb::api_to_ph((uint8_t)get_state()), p->tap_state());
    }
    state_move(1);

    // scan_in_partial with an early exit leaves the TAP in the requested state
    state_move(0);
    scan_io(0, 5, ir, tdo_ir, 1);
    uint8_t z5[5] = { 0 }, out[5] = { 0 };
    scan_in_partial(1, 40, 0, 32, z5, out, 0, 1);
    CHECK(out[0] == 0x01 && out[2] == 0x25 && out[3] == 0x10);
    CHECK_EQ(p->tap_state(), jtagbb::PH_RTI);

    // scan_only keeps the state
    state_move(4);
    uint8_t d[2] = { 0xFF, 0x01 }, t[2] = { 0 };
    scan_only(12, d, t);
    CHECK_EQ(p->tap_state(), jtagbb::PH_SHIFT_DR);
    CHECK_EQ(get_state(), JTAG_STATE_SHIFT_DR);
    CHECK_EQ(jtag_io_error(), 0);
    teardown();
}

// same chain results as the original engine: the golden trace replayed with the clean engine returns the same TDO
static void test_clean_matches_compat_tdo(const char* golden_path)
{
    printf("test_clean_matches_compat_tdo: %s\n", golden_path);
    std::vector<std::string> golden = read_lines(golden_path);
    CHECK(!golden.empty());
    if (golden.empty()) return;

    replay(golden, "conformance_clean.log", true);
    std::vector<std::string> ours = read_lines("conformance_clean.log");
    std::vector<std::string> a, b;
    for (size_t i = 0; i < golden.size(); ++i)
        if (starts_with(golden[i], "    TDO"))
        {
            size_t e = golden[i].find(']');
            a.push_back(golden[i].substr(0, e + 1));
        }
    for (size_t i = 0; i < ours.size(); ++i)
        if (starts_with(ours[i], "    TDO"))
        {
            size_t e = ours[i].find(']');
            b.push_back(ours[i].substr(0, e + 1));
        }
    CHECK_EQ(a.size(), b.size());
    size_t bad = 0;
    for (size_t i = 0; i < a.size() && i < b.size(); ++i)
        if (a[i] != b[i] && ++bad <= 3) printf("  MISMATCH %zu:\n    golden: %s\n    ours:   %s\n", i, a[i].c_str(), b[i].c_str());
    CHECK_EQ(bad, 0);
}

int main(int argc, char** argv)
{
    test_open_and_init();
    test_open_failure();
    test_io_timeout();
    test_speed();
    test_tap_commands();
    test_reset_tap_and_trst();
    test_scan_idcode();
    test_scan_chain_length();
    test_scan_out_in_only();
    test_scan_partial();
    test_scan_large_chunks();
    test_scan_only_stays_in_state();
    test_byte_order_config();
    test_gpio();
    test_gpio_polarity_and_pins();
    test_gpio_oe();
    test_misc_exports();
    test_engine_paths();
    test_engine_example_sequence();
    test_engine_blocks_of_seven();
    test_engine_shift();
    test_clean_api();
    for (int i = 1; i < argc; ++i) { test_conformance(argv[i]); test_clean_matches_compat_tdo(argv[i]); }

    printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
