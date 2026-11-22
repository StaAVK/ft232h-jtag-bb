// gpio.cpp - see gpio.h
#include "gpio.h"

#include "logging.h"

namespace jtagbb {

Gpio::Gpio(Mpsse& m, const Config& cfg)
    : m_(m), cfg_(cfg), shadow_(kShadowIdle), read_ok_(true)
{
}

void Gpio::drive(uint8_t pin, bool asserted, bool active_low)
{
    if (pin == kPinNone) return;
    // asserted + active low -> 0, asserted + active high -> 1, released -> the opposite
    m_.set_pin_level(pin, asserted ? !active_low : active_low);
}

void Gpio::apply()
{
    drive(cfg_.pin_trst, trst_asserted(), cfg_.trst_active_low);
    drive(cfg_.pin_dbreq, dbreq_asserted(), cfg_.dbreq_active_low);
    drive(cfg_.pin_sysrst, sys_reset_asserted(), cfg_.sysrst_active_low);
    if (cfg_.pin_flag0 != kPinNone)
        m_.set_pin_level(cfg_.pin_flag0, (shadow_ & 1u) != 0);
}

void Gpio::init_pins()
{
    shadow_ = kShadowIdle;
    if (cfg_.pin_trst != kPinNone) m_.set_pin_dir(cfg_.pin_trst, true);
    if (cfg_.pin_dbreq != kPinNone) m_.set_pin_dir(cfg_.pin_dbreq, true);
    if (cfg_.pin_sysrst != kPinNone) m_.set_pin_dir(cfg_.pin_sysrst, true);
    if (cfg_.pin_flag0 != kPinNone) m_.set_pin_dir(cfg_.pin_flag0, true);
    if (cfg_.pin_dbrdy != kPinNone) m_.set_pin_dir(cfg_.pin_dbrdy, false);
    apply();
    if (cfg_.pin_oe != kPinNone)
    {
        // the level is set before the pin becomes an output, and the pin is driven only after the idle levels above
        m_.set_pin_level(cfg_.pin_oe, !cfg_.oe_active_high);
        m_.set_pin_dir(cfg_.pin_oe, true);
        m_.set_pin_level(cfg_.pin_oe, cfg_.oe_active_high);
    }
    log_line("    GPIO: TRST#=%u SDBREQ#=%u SYS_RST#=%u SDBRDY=%u OE=%u (pin 0..7 ADBUS, 8..15 ACBUS, 255 none); outputs released, OE %s",
             cfg_.pin_trst, cfg_.pin_dbreq, cfg_.pin_sysrst, cfg_.pin_dbrdy, cfg_.pin_oe, cfg_.pin_oe != kPinNone ? "enabled" : "not used");
}

void Gpio::disable_oe()
{
    if (cfg_.pin_oe == kPinNone) return;
    m_.set_pin_level(cfg_.pin_oe, !cfg_.oe_active_high);
    log_line("    OE disabled (translator outputs high-impedance)");
}

bool Gpio::trst_asserted() const
{
    return (shadow_ & 0x80u) != 0;
}

bool Gpio::dbreq_asserted() const
{
    return (shadow_ & 0x02u) == 0;
}

bool Gpio::sys_reset_asserted() const
{
    return (shadow_ & 0x04u) != 0;
}

void Gpio::write_pin(bool assert_pin, unsigned pin)
{
    uint8_t mask = (pin < 8) ? (uint8_t)(1u << pin) : (uint8_t)0;

    if (assert_pin) shadow_ = (uint8_t)(shadow_ | mask);
    else            shadow_ = (uint8_t)(shadow_ & (uint8_t)~mask);
    apply();
    log_line("    PIN shadow=0x%02X  TRST#=%s SDBREQ#=%s SYS_RST#=%s", shadow_, trst_asserted() ? "asserted" : "released",
             dbreq_asserted() ? "asserted" : "released", sys_reset_asserted() ? "asserted" : "released");
}

void Gpio::write_outputs()
{
    apply();
}

void Gpio::jtag_trst(bool assert_trst)
{
    if (assert_trst) shadow_ = (uint8_t)(shadow_ | 0x80u);
    else             shadow_ = (uint8_t)(shadow_ & 0x7Fu);
    apply();
    log_line("    TRST# %s", assert_trst ? "asserted" : "released");
}

void Gpio::dbreq(bool assert_it)
{
    write_pin(!assert_it, 1);        // legacy sense: bit 1 low = asserted
}

void Gpio::sys_reset(bool assert_it)
{
    write_pin(assert_it, 2);
}

uint8_t Gpio::read_inputs()
{
    uint8_t result = 0;

    read_ok_ = true;
    if (cfg_.pin_dbrdy != kPinNone)
    {
        bool high = cfg_.pin_dbrdy >= 8;
        uint32_t off = m_.queue_read_gpio(high);
        if (m_.transact() && off != kNoRead)
        {
            uint8_t pins = m_.rx()[off];
            bool level = ((pins >> (cfg_.pin_dbrdy & 7u)) & 1u) != 0;
            bool seen = cfg_.dbrdy_active_high ? level : !level;
            if (seen) result |= 0x02;
        }
        else
            read_ok_ = false;
    }
    else
        read_ok_ = m_.flush();
    return result;
}

}  // namespace jtagbb
