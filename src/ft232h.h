// ft232h.h - FT232H transport (D2XX) and MPSSE command layer
//
//   FtPort  - raw byte pipe to the chip (open / configure / reset / close, write, read). Implemented with FTDI D2XX
//             (ftd2xx.dll is loaded at run time, no SDK import library is needed); unit tests plug in a software model.
//   Mpsse   - builds MPSSE command streams: clock, GPIO, TMS clocking, data shifting. Commands are queued and sent in one
//             USB write by transact(); the answers are read back in the order they were queued.
#pragma once

#include <stdint.h>
#include <stddef.h>

#include "config.h"

namespace jtagbb {

    const uint32_t kNoRead = 0xFFFFFFFFu;

    class FtPort
    {
    public:
        virtual ~FtPort() {}
        virtual bool   open(const Config& cfg) = 0;
        virtual bool   configure(const Config& cfg) = 0;   // reset, USB parameters, latency, bit mode MPSSE, purge
        virtual void   reset() = 0;                        // chip reset + purge
        virtual void   purge() = 0;
        virtual void   close() = 0;
        virtual bool   write(const uint8_t* data, uint32_t n) = 0;
        virtual uint32_t read(uint8_t* data, uint32_t n, unsigned timeout_ms) = 0;   // bytes actually read (== n unless timed out)
        virtual bool   is_open() const = 0;
    };

    typedef FtPort* (*FtPortFactory)();
    FtPort* ft_default_port_factory();                // D2XX
    void    ft_set_port_factory(FtPortFactory f);     // tests; nullptr restores the D2XX factory

    // error of the last transaction
    enum MpsseError { MPSSE_OK = 0, MPSSE_OPEN_FAILED = 1, MPSSE_IO_TIMEOUT = 5, MPSSE_IO_FAILED = 7 };

    class Mpsse
    {
    public:
        explicit Mpsse(const Config& cfg);
        ~Mpsse();

        // ---- transport life cycle ----
        bool     open();           // open + configure + synchronise + initialise MPSSE
        void     reset();          // chip reset, MPSSE re-initialised, pins back to the idle levels
        void     close();
        bool     is_open() const;
        int      error() const { return err_; }
        void     clear_error() { err_ = MPSSE_OK; }

        // ---- clock ----
        // sets TCK as close as possible below hz; returns the frequency really programmed
        uint32_t set_clock(uint32_t hz);
        uint32_t clock_hz() const { return hz_; }
        uint16_t clock_divisor() const { return div_; }

        // ---- GPIO: pins 0..7 = ADBUS, 8..15 = ACBUS ----
        void     set_pin_dir(uint8_t pin, bool output);
        void     set_pin_level(uint8_t pin, bool level);
        bool     pin_output_level(uint8_t pin) const;
        uint32_t queue_read_gpio(bool high_byte);   // result: pin levels of ADBUS (false) / ACBUS (true)

        // ---- JTAG shifting (queued) ----
        // n = 1..7 clocks; bits 0..n-1 of tms_tdi = TMS, bit 7 = TDI level during all n clocks. Returns the rx offset of the raw byte (read) or kNoRead.
        uint32_t queue_tms(uint8_t tms_tdi, unsigned n, bool read);
        // data bytes, TMS = 0, LSB first, TDI changes on the falling edge, TDO is sampled on the rising edge; n = 1..65536. out may be NULL (zeros / fill)
        uint32_t queue_bytes(const uint8_t* out, uint32_t n, uint8_t fill, bool read);
        // 1..8 bits of one byte, TMS = 0; the result byte has the bits in its upper n positions
        uint32_t queue_bits(uint8_t data, unsigned n, bool read);

        // ---- execution ----
        bool     transact();       // sends the queue (+ "send immediate") and reads all expected bytes; false on I/O error
        bool     flush();          // transact() when anything is queued
        const uint8_t* rx() const { return rx_; }
        uint32_t queued_bytes() const { return tx_n_; }
        bool     queue_failed() const { return overflow_; }

        // diagnostics for the trace
        uint32_t bytes_written() const { return stat_tx_; }
        uint32_t bytes_read() const { return stat_rx_; }

        const Config& config() const { return cfg_; }

    private:
        bool     init_mpsse();
        void     push(uint8_t b);
        void     push_gpio();
        uint32_t want(uint32_t n);

        enum { kTxMax = 70000, kRxMax = 70000 };

        const Config& cfg_;
        FtPort* port_;
        int      err_;
        uint32_t hz_;
        uint16_t div_;
        uint8_t  low_val_, low_dir_, high_val_, high_dir_;
        uint8_t  tx_[kTxMax];
        uint32_t tx_n_;
        uint8_t  rx_[kRxMax];
        uint32_t rx_expect_;
        bool     overflow_;
        uint32_t stat_tx_, stat_rx_;
    };

}  // namespace jtagbb
