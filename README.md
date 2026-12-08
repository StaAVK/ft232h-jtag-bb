# jtag_bb.dll on FT232H

A drop-in replacement for `jtag_bb.dll` (Macraigor Wiggler, LPT) with the same ABI: the Macraigor DLLs that load it (`Template.dll`, `Wigglers.dll`) work unmodified, while JTAG and the control signals go through an FTDI FT232H (MPSSE).

The library is used by:

- **AMD HDT6** and **AMD HDT7** (Hardware Debug Tool), through `Template.dll` / `Wigglers.dll`;
- **Macraigor OCD Commander** (set `driver_version` and `input_or` in `[jtag_bb]`, see [Settings](#jtag_bb--behaviour-and-diagnostics)).

## Contents

```
src\        DLL sources (C++): jtag_api, tap_controller, jtag_shift, gpio, ft232h, logging, config
tests\      software FT232H model + tests (no hardware needed)
jtag_bb_ft.sln, jtag_bb_ft.vcxproj, test_ft232h.vcxproj
jtag_bb.ini.sample     all settings
```

## Build and tests

Visual Studio 2022, x86. The DLL is built with the `v141_xp` toolset, so install the Visual Studio component **C++ Windows XP Support for VS 2017 (v141) tools**; the test project uses the default `v143` toolset.

```
msbuild jtag_bb_ft.sln -p:Configuration=Release -p:Platform=x86
bin\Release\test_ft232h.exe [path\to\golden.log ...]
```

`jtag_bb.dll` is produced in `bin\Release\`. Without arguments the test runs the unit checks against a software model of the FT232H. Call logs of the reference DLL can be passed as arguments: they are replayed through the new library and compared line by line.

## Installation

1. Install the **FTDI D2XX** driver (the 32-bit `ftd2xx.dll` must be present on the system); the FT232H stays in its default mode (do not change the EEPROM).
2. In the directory that holds the Macraigor DLLs (`Template.dll`, `Wigglers.dll`) back up the original `jtag_bb.dll` and put the new `jtag_bb.dll` there.
3. If needed, copy `jtag_bb.ini.sample` to `jtag_bb.ini` next to the DLL and edit it (device selection, pins, frequencies).
4. For diagnostics set `[jtag_bb] trace=1`: `jtag_bb_ft.log` is written in the reference trace format (`###…`, `STATE`, `CMD`, `DATA`, `BURST`, `WIRE`, `TDO` lines), which can be diffed against golden traces.

If `ftd2xx.dll` is missing, the DLL does not crash: `init_jtag_controller` fails and `jtag_io_error()` returns 1.

## Wiring (default)

| FT232H | Signal | Direction |
|---|---|---|
| ADBUS0 | TCK | output |
| ADBUS1 | TDI | output |
| ADBUS2 | TDO | input |
| ADBUS3 | TMS | output |
| ADBUS4 | TRST# | output |
| ADBUS5 | SDBREQ# | output |
| ADBUS6 | SDBRDY | input |
| ACBUS0 | SYS_RST# (reset through Q1, active high) | output |
| ACBUS1 | translator OE, active high | output |
| GND | GND | — |

FT232H I/O is 3.3 V, so the signals must be level-shifted to the target's VCORE (JTAG I/O voltage) by translators on the adapter board. Pins and polarities can be changed in `[pins]`; ADBUS0..3 (TCK, TDI, TDO, TMS) are fixed by MPSSE.

**OE:** the DLL enables the translator outputs (C1, ACBUS1) as the last step of `init_jtag_controller`, after the initial levels are set, and disables them when the DLL unloads. With `oe=none` the DLL does not touch OE, so the translators must be enabled by the board itself.

## TCK frequency

The Macraigor DLLs call `jtag_speed(1..8)`, which maps to a legacy cable divisor 0..7; the `[speed] tck_hz0..7` table turns the divisor into an FT232H TCK frequency (range 458 Hz … 30 MHz, the actual frequency never exceeds the requested one). They always ask for speed 1, i.e. `tck_hz0` (1 MHz by default).

## TAP engine

- `tap_engine=compat` (default): TAP transitions use the original command table. The tracked state is the requested one, as in the original, and traces match the reference DLL bit for bit.
- `tap_engine=clean`: a real 16-state IEEE 1149.1 TAP model (`TapController`) with shortest TMS paths. The TAP is guaranteed to be where it was asked to go; clock counts differ from the reference, but TDO data is the same.

## Differences from the original

- `jtag_io_error()`: 1 — device or MPSSE unavailable; 5 — timeout or USB failure; 6 — invalid configuration. Codes 2 and 3 (EPP-related) never occur.
- The `port` argument of `init_jtag_controller` is stored for `jtag_get_base_address` and otherwise ignored; the device is selected in the ini (`serial`, `description` or `device_index`).
- The device is opened once; repeated `init_jtag_controller` calls only change the speed.
- `bdm_shift`, `jtag_discrete_io` and `scan_chain_position` are stubs, as in the original.

## Settings

Settings are read from an ini file next to the DLL with the same base name (`jtag_bb.dll` → `jtag_bb.ini`). Every key is optional; without the file the built-in defaults below are used. Out-of-range values fall back to the default.

### `[ft232h]` — device and USB

| Key | Default | Description |
|---|---|---|
| `serial` | — | Open the FT232H with this serial number. Takes priority over `description` and `device_index`. |
| `description` | — | Open the FT232H with this USB description string. Takes priority over `device_index`. |
| `device_index` | `0` | Index of the FTDI device to open (0 = first) when `serial` and `description` are empty. |
| `latency_ms` | `1` | USB latency timer, 1..255 ms. Lower is faster for reads. |
| `io_timeout_ms` | `1000` | Timeout of one USB exchange, ms (minimum 10). On timeout `jtag_io_error()` returns 5. |
| `chunk_bytes` | `4096` | Largest data command sent before its answer is read, 16..16384 bytes. Long scans are split into chunks of this size to avoid USB FIFO stalls. |

### `[pins]` — target signals

Pin numbers: `4..7` = ADBUS4..7, `8..15` = ACBUS0..7, `none` = not connected. ADBUS0..3 are reserved for TCK, TDI, TDO, TMS and cannot be assigned.

| Key | Default | Description |
|---|---|---|
| `trst` | `4` | TRST# output. |
| `dbreq` | `5` | SDBREQ# output (debug request). |
| `sys_rst` | `8` | SYS_RST# output. |
| `dbrdy` | `6` | SDBRDY input (debug ready, reported as bit 1 of `read_inputs()`). |
| `flag0` | `none` | Legacy output bit 0 (a Wigglers.dll flag, not a target signal). |
| `oe` | `9` | Output enable of the level translators. Set to an output in the disabled state at start-up, enabled as the last step of `init_jtag_controller` (after the other lines reach their idle levels) and disabled when the DLL unloads. With `none` the DLL does not drive OE and the board must enable the translators itself. |
| `oe_active_high` | `1` | `1` = OE is enabled by a high level. |
| `trst_active_low` | `1` | `1` = asserted TRST# drives the pin to 0 V. |
| `dbreq_active_low` | `1` | `1` = asserted SDBREQ# drives the pin to 0 V. |
| `sys_rst_active_low` | `0` | `1` = asserted SYS_RST# drives the pin to 0 V; `0` = drives it high, for an inverting stage (e.g. a transistor that pulls SYS_RST# low). |
| `dbrdy_active_high` | `1` | `1` = SDBRDY is reported when the pin is high. |

All outputs start in the inactive state.

### `[speed]` — TCK frequency

| Key | Default | Description |
|---|---|---|
| `tck_hz0` … `tck_hz7` | `1000000`, `500000`, `250000`, `125000`, `62500`, `31250`, `15625`, `7812` | TCK in Hz for `jtag_speed(1)` … `jtag_speed(8)` (see [TCK frequency](#tck-frequency)). Range 458..30000000; an out-of-range value becomes 7812. |

The default values are conservative and were not measured on the original LPT cable; raise `tck_hz0` if the target allows it.

### `[jtag_bb]` — behaviour and diagnostics

| Key | Default | Description |
|---|---|---|
| `tap_engine` | `compat` | `compat` or `clean`, see [TAP engine](#tap-engine). |
| `trace` | `0` | `1` = write a call trace (`###…`, `STATE`, `CMD`, `DATA`, `BURST`, `WIRE`, `TDO` lines) to `log_file`. |
| `log_file` | `jtag_bb_ft.log` | Trace file. A relative path is relative to the current directory of the process that loads the DLL. |
| `log_append` | `0` | `1` = append to the trace file instead of overwriting it. |
| `driver_version` | `1` | Value returned by `jtag_driver_version()` (decimal or `0x` hex). Macraigor OCD Commander requires `0x2002` or higher. |
| `input_or` | `0` | Bits ORed into every `read_inputs()` result (decimal or `0x` hex). Macraigor OCD Commander treats `0x10` as "target powered". |

## License

GNU General Public License v2.0, see [LICENSE](LICENSE).

