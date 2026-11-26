# MIPS Test Mode: Status and Improvement Plan

Status: first fixes and DC bias, RF driver and ESI simulation done (November 26, 2026); the remaining items below are planned.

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

## Simulated modules (done November 26, 2026)

A `TestMode` build simulates these modules (`src/TestSim.cpp`, `include/TestSim.h`):

| Board | Address | Module | Channels |
|---|---|---|---|
| A | 0x50 | RF driver, model 1 (Rev 3 defaults) | RF 1-2 |
| A | 0x52 | DC bias, 250 V | DC 1-8 |
| A | 0x54 | ESI, Rev 1 | HV 1-2 |
| B | 0x52 | DC bias, 250 V | DC 9-16 |

`TSIM` lists them and the noise scale. How it works:
- `ReadEEPROM`, `ReadEEPROMext` and `WriteEEPROM` (`src/Hardware.cpp`) use a RAM EEPROM image per
  simulated module, filled with the module's defaults from `src/Variants.cpp`, so the normal
  `ScanHardware()` code finds and initializes the modules. Module saves (`SAVEM`, front panel save)
  write the image, so save and restore can be tested until the next reset. Any other board and
  address answers like an empty slot.
- The chip level ADC and DAC functions (`AD7998`, `AD7994`, `AD5593*`, `AD5625*`) return at once
  with zero counts, so nothing waits on missing hardware and no TWI errors are counted.
- Each module's readback code has a `TestMode` block that replaces the ADC values:
  - DC bias (`src/DCbias.cpp`): channel readback = setpoint, plus the channel offset for channels
    in the offset mask; offset readback = offset setpoint; 0 with the supply off. The readback
    trip test stays quiet.
  - ESI (`src/ESI.cpp`): voltage readback = the ramped setpoint of an enabled channel, 0 when
    disabled; current 0.
  - RF driver (`src/RFdriver.cpp`): level = drive x 12 Vp-p per % at a 1.1 MHz resonance with an
    80 kHz bandwidth (`SimRFlevel`), so manual mode reports a level, auto mode converges and
    auto-tune finds the peak; power = drive^2 / 250 W (10 W at 50 %).
- Readback noise (`SimNoise`), uniform random, scaled by `STSIMNOISE,<scale>` (0 = off, exact
  readbacks; 1 = normal, the default; `GTSIMNOISE` returns it): DC bias channels and offset
  +/-0.1 V; ESI voltage +/-0.5 V, ESI current 0 to 0.01 mA (10x under the 0.1 mA default trip);
  RF level +/-0.5 % plus up to 0.5 Vp-p at zero drive, RF+ and RF- independent; RF power +/-0.5 %.
  The noise stays far inside the DC bias readback trip and the ESI current trip.
- Release builds contain none of this: every hook is inside `#ifdef TestMode` (checked, the
  `dueUSB` firmware has no simulation symbols or `TSIM` command).

Tested on a bare Due, November 26, 2026:
- `ABOUT` lists the four modules; `GCHAN` reports 16 DC bias, 2 RF and 2 ESI channels.
- DC bias: `SDCPWR,ON`; `SDCB`/`GDCBV` readbacks match on both boards; `SDCBOF`; profile with an
  offset (`SDCBPROOFF`, `ADCBPRO`) sets the offset on both boards; `TDCBPRO` toggling; `SAVEM,DCB`
  then `RESTOREM,DCB` restores the saved setpoint; supply stays on, no trips, `TWIERROR` 0.
- ESI: `SHV`, `SHVENA`, `GHVV` follows the ramp to 1000 and -1500 V, `SHVDIS` gives 0 V and OFF.
- RF driver: 30 % at 1 MHz reads about 134 Vp-p and 3.6 W; `SRFMODE,AUTO` with `SRFVLT,200`
  settles at 200 Vp-p (about 45 % drive); `TUNERFCH` from 1 MHz settles at 1.11 MHz.

## Remaining work

### 1. More simulated modules and a selectable set

Done for DC bias, RF driver and ESI (above). Still to do, using the same pattern (EEPROM image in
`simModules[]`, a `TestMode` readback block in the module):
- **Selectable set.** A host command, for example `STESTMODS,<list>`, saved in `MIPSconfigData`
  (or a file on the SD card if present) and read by `ScanHardware()`, instead of the fixed table.
- **Readback error injection.** A test command that offsets a chosen readback, so the host's trip
  and alarm handling (DC bias supply trip, ESI current trip) can be tested.
- **More modules, in order:** Twave and ARB; RF QUAD (including `QSCAN` with a synthetic spectrum);
  FAIMS, HVPS and filament (replacing the `TestFilament` special case). Modules that talk to their
  own processor over TWI (ARB, RF QUAD, FAIMSfb, DCB switch, model 2 RF driver) also need a stub
  for their TWI command interface that ACKs writes and returns stored values.
- Risk: low to medium, contained to `TestMode` builds; keep every hook inside `#ifdef TestMode`.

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
