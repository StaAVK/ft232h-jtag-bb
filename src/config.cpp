// config.cpp - see config.h
#include "config.h"

#include <windows.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

namespace jtagbb {

namespace {

// pin value in the ini: "none" or a number 0..15
uint8_t read_pin(const char* ini, const char* key, uint8_t def)
{
    char buf[16];
    int v;

    GetPrivateProfileStringA("pins", key, "", buf, sizeof(buf), ini);
    if (!buf[0]) return def;
    if (_stricmp(buf, "none") == 0 || _stricmp(buf, "off") == 0) return kPinNone;
    v = atoi(buf);
    if (v < 4 || v > 15) return def;     // ADBUS0..3 belong to JTAG
    return (uint8_t)v;
}

bool read_bool(const char* ini, const char* sec, const char* key, bool def)
{
    return GetPrivateProfileIntA(sec, key, def ? 1 : 0, ini) != 0;
}

}  // namespace

void config_defaults(Config& c)
{
    static const uint32_t kHz[8] = { 1000000, 500000, 250000, 125000, 62500, 31250, 15625, 7812 };
    int i;

    memset(&c, 0, sizeof(c));
    c.device_index = 0;
    c.latency_ms = 1;
    c.io_timeout_ms = 1000;
    c.chunk_bytes = 4096;

    c.pin_trst = 4;        // ADBUS4
    c.pin_dbreq = 5;       // ADBUS5
    c.pin_sysrst = 8;      // ACBUS0
    c.pin_dbrdy = 6;       // ADBUS6 (input)
    c.pin_flag0 = kPinNone;
    c.pin_oe = 9;          // ACBUS1
    c.oe_active_high = true;
    c.trst_active_low = true;
    c.dbreq_active_low = true;
    c.sysrst_active_low = false;
    c.dbrdy_active_high = true;

    for (i = 0; i < 8; ++i) c.tck_hz[i] = kHz[i];

    c.tap_clean = false;
    c.trace = false;
    c.log_append = false;
    c.driver_version = 1;
    c.input_or = 0;
    strcpy(c.log_file, "jtag_bb_ft.log");
}

void config_load(Config& c, const char* ini)
{
    int i;
    char key[16];
    char buf[260];

    config_defaults(c);
    if (!ini || !ini[0]) return;

    c.device_index = (int)GetPrivateProfileIntA("ft232h", "device_index", c.device_index, ini);
    GetPrivateProfileStringA("ft232h", "serial", "", c.serial, sizeof(c.serial), ini);
    GetPrivateProfileStringA("ft232h", "description", "", c.description, sizeof(c.description), ini);
    c.latency_ms = (unsigned)GetPrivateProfileIntA("ft232h", "latency_ms", (int)c.latency_ms, ini);
    if (c.latency_ms < 1 || c.latency_ms > 255) c.latency_ms = 1;
    c.io_timeout_ms = (unsigned)GetPrivateProfileIntA("ft232h", "io_timeout_ms", (int)c.io_timeout_ms, ini);
    if (c.io_timeout_ms < 10) c.io_timeout_ms = 1000;
    c.chunk_bytes = (unsigned)GetPrivateProfileIntA("ft232h", "chunk_bytes", (int)c.chunk_bytes, ini);
    if (c.chunk_bytes < 16 || c.chunk_bytes > 16384) c.chunk_bytes = 4096;

    c.pin_trst = read_pin(ini, "trst", c.pin_trst);
    c.pin_dbreq = read_pin(ini, "dbreq", c.pin_dbreq);
    c.pin_sysrst = read_pin(ini, "sys_rst", c.pin_sysrst);
    c.pin_dbrdy = read_pin(ini, "dbrdy", c.pin_dbrdy);
    c.pin_flag0 = read_pin(ini, "flag0", c.pin_flag0);
    c.pin_oe = read_pin(ini, "oe", c.pin_oe);
    c.oe_active_high = read_bool(ini, "pins", "oe_active_high", c.oe_active_high);
    c.trst_active_low = read_bool(ini, "pins", "trst_active_low", c.trst_active_low);
    c.dbreq_active_low = read_bool(ini, "pins", "dbreq_active_low", c.dbreq_active_low);
    c.sysrst_active_low = read_bool(ini, "pins", "sys_rst_active_low", c.sysrst_active_low);
    c.dbrdy_active_high = read_bool(ini, "pins", "dbrdy_active_high", c.dbrdy_active_high);

    for (i = 0; i < 8; ++i)
    {
        _snprintf(key, sizeof(key), "tck_hz%d", i);
        c.tck_hz[i] = (uint32_t)GetPrivateProfileIntA("speed", key, (int)c.tck_hz[i], ini);
        if (c.tck_hz[i] < 458 || c.tck_hz[i] > 30000000u) c.tck_hz[i] = 7812;   // MPSSE range of the FT232H
    }

    GetPrivateProfileStringA("jtag_bb", "tap_engine", "compat", buf, sizeof(buf), ini);
    c.tap_clean = (_stricmp(buf, "clean") == 0);
    c.trace = read_bool(ini, "jtag_bb", "trace", c.trace);
    c.log_append = read_bool(ini, "jtag_bb", "log_append", c.log_append);
    GetPrivateProfileStringA("jtag_bb", "driver_version", "", buf, sizeof(buf), ini);
    if (buf[0]) c.driver_version = (uint16_t)strtoul(buf, nullptr, 0);
    GetPrivateProfileStringA("jtag_bb", "input_or", "", buf, sizeof(buf), ini);
    if (buf[0]) c.input_or = (uint8_t)strtoul(buf, nullptr, 0);
    GetPrivateProfileStringA("jtag_bb", "log_file", c.log_file, buf, sizeof(buf), ini);
    if (buf[0]) strncpy(c.log_file, buf, sizeof(c.log_file) - 1);
}

}  // namespace jtagbb
