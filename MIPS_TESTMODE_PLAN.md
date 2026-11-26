# MIPS Test Mode: Status and Improvement Plan

Status: first fixes done (November 26, 2026); the remaining items below are planned, not started.

## Purpose

Test mode builds a MIPS firmware that runs on a bare Arduino Due, with no MIPS chassis, power
supply or modules, so the MIPS host software can be tested against it. Test firmware removes
safety checks and must never be loaded on a real MIPS system.

## How to build

```
pio run -e dueTest        # TestMode build, writes firmware/MIPS_Version<x.xxx>t.bin
```

`env:dueTest` in `platformio.ini` adds `-DTestMode`; `Variants.h` does not need editing. To make
it the default build (plain `pio run` and the PlatformIO toolbar), set `default_envs = dueTest` in
the `[platformio]` section at the top of `platformio.ini`. `TestFilament` and `TestTwave` are
enabled by uncommenting them under `env:dueTest`'s `build_flags` (or in `include/Variants.h`).

Tested November 26, 2026 on a bare Arduino Due (native USB port): `GVER` returns
`Version 1.269t`, `ISPWR` returns ON, `ABOUT` lists no modules, module commands NAK as expected,
and a 200 loop digital output table (`STBLDAT`, `SMOD,TBL`, `TBLSTRT`) ran to completion and
returned to READY, then `SMOD,LOC` to IDLE, with no resets.

## Flags and what they do

| Flag | Effect |
|---|---|
| `TestMode` | Skips `WDT_Setup()`; skips the wait for the front panel button at sign on (the pin floats on a bare Due); skips the power off loop in `MIPSsystemLoop()`; a button press does not abort table mode; WiFi defaults to access point mode; `ReadVin()` reports 24 V so main power always looks on. |
| `TestFilament` | Creates a simulated filament module on board A, address 0x50, whose current readback equals its setpoint. |
| `TestTwave` | Creates two Twave modules at 0x52 and enables the compressor. |

Any of the three adds `t` to the version string (`GVER`, the sign on screen) and to the firmware
file name, so a host and a person can tell test firmware from a release.

## Done (November 26, 2026)

- `TestFilament` compile error fixed: `Filament_init()` now takes a board and an address
  (`src/MIPS.cpp`, `ScanHardware()`).
- Main power always on in `TestMode`: `ReadVin()` (`src/ADCdrv.cpp`) returns 24 V. Before this the
  unconnected A8 input read low on a bare Due, so the boot treated main power as off (backlight held
  off) and table mode stopped as soon as it started (`src/Table.cpp`, the `ReadVin() < 10.0` checks).
- Version suffix `t` (`TestModev` in `src/MIPS.cpp`); `rename_firmware.py` and `print_variant.py`
  detect a test build from `Variants.h` or the build flags.
- `env:dueTest` build target added to `platformio.ini`.

## Remaining work

### 1. Simulated modules (main item)

On a bare Due no module EEPROM is found at power up, so most module commands are never added and
the host software sees no DC bias, RF driver, ESI, ARB, RF QUAD, FAIMS or HVPS hardware. Only
filament and Twave can be simulated today, each with its own special case code.

Plan:
- **Central fake hardware layer, `TestMode` only.** Instead of test code in every module, intercept
  the low level device access in `src/Hardware.cpp` and `src/TWIext.cpp`:
  - EEPROM reads (`ReadEEPROM`, `ReadEEPROMext`) return the default settings structure of the
    simulated module type at that board and address (the `BoardVariants[]` defaults in
    `src/Variants.cpp`), so the normal `ScanHardware()` path finds and initializes the module.
  - DAC writes (`AD5668`, `AD5625`, `AD5593writeDAC`, ...) store the counts per board, address and
    channel.
  - ADC reads (`AD7998`, `AD7994`, `AD5593readADC`, ...) return the value written to the matching
    DAC channel, scaled by the module's calibration, so readbacks track setpoints (a loopback
    model). Modules with readbacks that do not map one to one onto a DAC (RF level, power, ESI
    current) need a small per module model.
  - TWI module command interfaces (ARB, RF QUAD, FAIMSfb, DCB switch and others that talk to their
    own processor over TWI) need a stub that ACKs writes and returns stored values for reads.
- **Choosing the simulated modules.** A saved test configuration, for example a host command
  `STESTMODS,<list>` stored in `MIPSconfigData` or a file on the SD card if present, read by
  `ScanHardware()`. Default set: 2 DC bias boards (16 channels), 1 RF driver (2 channels),
  1 ESI module.
- **Trip logic.** With readbacks tracking setpoints the DC bias and ESI readback trips should stay
  quiet; add a test command to inject a readback error so the host's trip handling can be tested.
- **Order:** DC bias and RF driver first (most used by the host software), then ESI, Twave and ARB,
  then RF QUAD (including QSCAN with a synthetic spectrum), FAIMS, HVPS and filament (replacing the
  `TestFilament` special case).
- Risk: medium, but contained to `TestMode` builds. The fake layer must not be compiled into
  release builds; keep every hook inside `#ifdef TestMode`.

### 2. Second watchdog

`WDT_Setup()` returns early in `TestMode`, but `watchdogEnable()` at the end of `setup()`
(`src/MIPS.cpp`) still arms a 2 second hardware watchdog. That is fine while the main loop runs.
If simulated hardware code ever waits on a device that does not answer, the Due resets in a loop
and the host only sees the port drop. Decide: skip `watchdogEnable()` in `TestMode` too, or keep it
and make sure the reset reason (`STATUS`) is easy to see. Small change, low risk.

### 3. Documentation

Add a short "Test firmware" section to `README.md` (or keep this file as the reference):
purpose, `pio run -e dueTest`, what is simulated, the `t` version suffix, and the warning that test
firmware must never be loaded on a real MIPS. Low risk.

## Risks

- All changes are inside `TestMode` (or the other test flags) except the version suffix, the
  build target and the naming scripts, which do not change a release build (checked: release
  builds still report `Version 1.269` and produce `MIPS_Version1.269.bin`).
- Main risk: a test build loaded on a real instrument. Test mode skips the power checks, the
  watchdog setup and the button abort. The `t` suffix makes this visible; the host software could
  also warn when `GVER` ends in `t`.
