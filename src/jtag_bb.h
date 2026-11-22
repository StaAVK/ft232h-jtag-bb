/*
 * jtag_bb.h - preliminary header for jtag_bb.dll (Macraigor parallel-port "bit-bang" Wiggler driver)
 *
 * Reconstructed by static analysis only: export names, ordinals, argument layout and behaviour were taken from the
 * disassembly of the original DLL and of the code that calls it. Verified against the reference DLL traces and on hardware.
 *
 * Target: 32-bit x86 only (PE32, Delphi-built). All exports are __cdecl (caller cleans the stack),
 * names are undecorated, ordinals are 1..28. BYTE/WORD arguments occupy a full 32-bit stack slot.
 * There is no import library: load with LoadLibrary/GetProcAddress, or build one from a .def file.
 *
 * Global, single-instance, not thread-safe. Hardware access goes through \\.\MAC_MOT (mac_mot.sys) on NT.
 */
#ifndef JTAG_BB_H
#define JTAG_BB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define JTAGBB_CALL __cdecl

/* ---- TAP states (argument "end_state" / "state", result of get_state) ---- */
enum jtag_state {
    JTAG_STATE_TEST_LOGIC_RESET = 0,
    JTAG_STATE_RUN_TEST_IDLE    = 1,
    JTAG_STATE_PAUSE_DR         = 2,
    JTAG_STATE_PAUSE_IR         = 3,
    JTAG_STATE_SHIFT_DR         = 4,
    JTAG_STATE_SHIFT_IR         = 5,
    JTAG_STATE_UNKNOWN          = 6   /* initial value of the tracked state; valid only as get_state() result */
};

/* ---- "mode" argument of scan_out / scan_in / scan_io / scan_in_partial ---- */
enum jtag_scan_mode {
    JTAG_SCAN_IR = 0,
    JTAG_SCAN_DR = 1                 /* any non-zero value shifts DR, but only 1 is logged as DR */
};

/* ---- jtag_init_controller "port": 1..3 are mapped to LPT bases, any other value is used as a raw I/O base ---- */
enum jtag_lpt {
    JTAG_LPT1 = 1,                   /* 0x378 */
    JTAG_LPT2 = 2,                   /* 0x278 */
    JTAG_LPT3 = 3                    /* 0x3BC */
};

/* ---- jtag_driver_configuration() flags. Each of bits 0..31 is (re)applied on every call. ---- */
enum jtag_cfg {
    JTAG_CFG_REVERSE_BYTES  = 0x01,  /* buffer byte index walks downwards (writes [0x40c2ac])            */
    JTAG_CFG_SWAP16         = 0x02,  /* buffers are big-endian 16-bit words; DLL swaps via internal copy  */
    JTAG_CFG_TDI_FILL_FF    = 0x04,  /* filler TDI byte is 0xFF instead of 0x00 (scan_only/partial/NULL) */
    JTAG_CFG_ALT_TMS_TABLE  = 0x08,  /* alternate TAP-navigation byte table; exact meaning unresolved     */
    JTAG_CFG_VALID_MASK     = 0x0F   /* any bit >= 4 set => jtag_io_error() will report JTAG_ERR_BAD_CONFIG   */
};
/* Template.dll only ever uses 0 and 3 (REVERSE_BYTES | SWAP16). SWAP16 without REVERSE_BYTES walks off the buffer. */

/* ---- jtag_io_error() codes (read-and-clear) ---- */
enum jtag_io_err {
    JTAG_ERR_NONE         = 0,
    JTAG_ERR_NO_CABLE     = 1,       /* init: cable probe failed; speed is NOT programmed                 */
    JTAG_ERR_NO_EPP       = 2,       /* init: cable found but fast (EPP-like) mode unavailable, SPP used; speed IS programmed */
    JTAG_ERR_PROBE_FAIL3  = 3,       /* init: all four loop-back probes matched; speed NOT programmed      */
    JTAG_ERR_TIMEOUT      = 5,       /* handshake poll counter ran out during a transfer                   */
    JTAG_ERR_BAD_CONFIG   = 6        /* jtag_driver_configuration() received a bit >= 4                    */
};

/* ---- read_inputs() result: two multiplexed 4-pin reads of the LPT status register ---- */
#define JTAG_INPUTS_LOW_NIBBLE_MASK   0x0F
#define JTAG_INPUTS_HIGH_NIBBLE_MASK  0xF0
/* Template.dll tests (result & 0x02). Upper 24 bits of EAX are undefined: always mask with 0xFF. */

/* ======================= exports (ordinal in comment) ======================= */

/* 1 */  void     JTAGBB_CALL reset_tap(uint8_t trst, uint8_t end_state);
/* 2 */  void     JTAGBB_CALL state_move(uint8_t state);
/* 3 */  void     JTAGBB_CALL state_jump(uint8_t state);                 /* only overwrites the tracked state, no clocking */
/* 4 */  void     JTAGBB_CALL scan_out(uint8_t mode, uint16_t bits, const uint8_t *tdi, uint8_t end_state);
/* 5 */  void     JTAGBB_CALL scan_in (uint8_t mode, uint16_t bits,       uint8_t *tdo, uint8_t end_state);
/* 6 */  void     JTAGBB_CALL scan_io (uint8_t mode, uint16_t bits, const uint8_t *tdi, uint8_t *tdo, uint8_t end_state);
/* 7 */  uint32_t JTAGBB_CALL bdm_shift(uint8_t a, uint16_t b, uint32_t c, uint32_t d);   /* NO-OP stub; result is junk */
/* 8 */  void     JTAGBB_CALL init_jtag_controller(uint16_t port, int32_t speed);         /* check jtag_io_error() afterwards */
/* 9 */  void     JTAGBB_CALL release_to_os(void);                       /* PeekMessageA */
/* 10 */ void     JTAGBB_CALL os_delay(uint16_t milliseconds);           /* Sleep */
/* 11 */ void     JTAGBB_CALL write_outputs(uint8_t value);              /* argument is IGNORED: re-emits the shadow byte */
/* 12 */ void     JTAGBB_CALL write_pin(uint8_t assert_pin, uint8_t pin);/* pin 0..7 of the output shadow; pin >= 8 is a no-op */
/* 13 */ void     JTAGBB_CALL jtag_speed(int32_t speed);                 /* 1..8 -> divisor 0..7; <=0 -> 0; >8 -> 7 */
/* 14 */ uint8_t  JTAGBB_CALL read_inputs(void);
/* 15 */ void     JTAGBB_CALL jtag_discrete_io(uint8_t value);           /* NO-OP stub */
/* 16 */ void     JTAGBB_CALL jtag_trst(uint8_t assert_trst);            /* bit 7 of the output shadow */
/* 17 */ void     JTAGBB_CALL jtag_divisor(uint16_t divisor);            /* same body as jtag_speed (zero-extended) */
/* 18 */ void     JTAGBB_CALL jtag_set_base_address(uint16_t base);      /* raw I/O base, NOT the 1..3 LPT index */
/* 19 */ uint16_t JTAGBB_CALL jtag_get_base_address(void);               /* 0 until init/set was called */
/* 20 */ void     JTAGBB_CALL scan_chain_position(void);                 /* NO-OP stub (logging only) */
/* 21 */ void     JTAGBB_CALL jtag_logging_on(void);                     /* creates "jtag.log" in the current directory */
/* 22 */ void     JTAGBB_CALL jtag_logging_off(void);
/* 23 */ void     JTAGBB_CALL jtag_driver_configuration(uint32_t flags);
/* 24 */ void     JTAGBB_CALL scan_in_partial(uint8_t mode,
                                              uint16_t bits_out,         /* total bits clocked                      */
                                              uint16_t start_bit,        /* first bit to capture                    */
                                              uint16_t bits_in,          /* number of bits to capture               */
                                              const uint8_t *tdi,        /* NULL => filler byte (not with SWAP16)   */
                                              uint8_t *tdo,              /* bytes outside the window set to 0xCC    */
                                              uint8_t run_to_end,        /* 0 => stop clocking after last wanted byte */
                                              uint8_t end_state);
/* 25 */ uint8_t  JTAGBB_CALL jtag_io_error(void);                       /* returns last error code and CLEARS it */
/* 26 */ uint16_t JTAGBB_CALL jtag_driver_version(void);                 /* constant 1 */
/* 27 */ void     JTAGBB_CALL scan_only(uint16_t bits, const uint8_t *tdi /* may be NULL */, uint8_t *tdo /* may be NULL */);
/* 28 */ uint8_t  JTAGBB_CALL get_state(void);                           /* enum jtag_state, tracked in software */

/* ---- function-pointer types for GetProcAddress ---- */
typedef void     (JTAGBB_CALL *PFN_reset_tap)(uint8_t, uint8_t);
typedef void     (JTAGBB_CALL *PFN_state_move)(uint8_t);
typedef void     (JTAGBB_CALL *PFN_state_jump)(uint8_t);
typedef void     (JTAGBB_CALL *PFN_scan_out)(uint8_t, uint16_t, const uint8_t *, uint8_t);
typedef void     (JTAGBB_CALL *PFN_scan_in)(uint8_t, uint16_t, uint8_t *, uint8_t);
typedef void     (JTAGBB_CALL *PFN_scan_io)(uint8_t, uint16_t, const uint8_t *, uint8_t *, uint8_t);
typedef uint32_t (JTAGBB_CALL *PFN_bdm_shift)(uint8_t, uint16_t, uint32_t, uint32_t);
typedef void     (JTAGBB_CALL *PFN_init_jtag_controller)(uint16_t, int32_t);
typedef void     (JTAGBB_CALL *PFN_release_to_os)(void);
typedef void     (JTAGBB_CALL *PFN_os_delay)(uint16_t);
typedef void     (JTAGBB_CALL *PFN_write_outputs)(uint8_t);
typedef void     (JTAGBB_CALL *PFN_write_pin)(uint8_t, uint8_t);
typedef void     (JTAGBB_CALL *PFN_jtag_speed)(int32_t);
typedef uint8_t  (JTAGBB_CALL *PFN_read_inputs)(void);
typedef void     (JTAGBB_CALL *PFN_jtag_discrete_io)(uint8_t);
typedef void     (JTAGBB_CALL *PFN_jtag_trst)(uint8_t);
typedef void     (JTAGBB_CALL *PFN_jtag_divisor)(uint16_t);
typedef void     (JTAGBB_CALL *PFN_jtag_set_base_address)(uint16_t);
typedef uint16_t (JTAGBB_CALL *PFN_jtag_get_base_address)(void);
typedef void     (JTAGBB_CALL *PFN_scan_chain_position)(void);
typedef void     (JTAGBB_CALL *PFN_jtag_logging_on)(void);
typedef void     (JTAGBB_CALL *PFN_jtag_logging_off)(void);
typedef void     (JTAGBB_CALL *PFN_jtag_driver_configuration)(uint32_t);
typedef void     (JTAGBB_CALL *PFN_scan_in_partial)(uint8_t, uint16_t, uint16_t, uint16_t, const uint8_t *, uint8_t *, uint8_t, uint8_t);
typedef uint8_t  (JTAGBB_CALL *PFN_jtag_io_error)(void);
typedef uint16_t (JTAGBB_CALL *PFN_jtag_driver_version)(void);
typedef void     (JTAGBB_CALL *PFN_scan_only)(uint16_t, const uint8_t *, uint8_t *);
typedef uint8_t  (JTAGBB_CALL *PFN_get_state)(void);

#ifdef __cplusplus
}
#endif

#endif /* JTAG_BB_H */
