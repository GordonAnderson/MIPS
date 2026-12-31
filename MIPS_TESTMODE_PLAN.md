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
| B | 0x50 | RF QUAD, Rev 1 or 3 (added December 31, 2026, `SimQUAD`) | RFA 1 |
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

## Simulated digital input for RPT (added December 1, 2026)

A test build can drive one digital input, Q to X, with a square wave, processed exactly as a real
pin change (`DIOsimEdge` in `src/DIO.cpp`, made by `SimDItask` in `src/TestSim.cpp`, called from the
main loop in `ProcessSerial`). So `RPT,R,CHANGE` produces `DIC,R,CHANGED,<millis>` reports as on
hardware, two per period (one per period for `RISING` or `FALLING`); `MDIO` monitoring with the `RDIO` change flag,
the report hold off and `MIRROR` work the same way, and `GDIO,R` returns the simulated level.

| Command | Effect |
|---|---|
| `SRPTF,<Hz>` | Simulates the input most recently enabled with `RPT` at Hz (0.01 to 500); 0 stops. NAK if no `RPT` is set (`RPT,<in>,OFF` clears it) |
| `GRPTF` | Returns the RPT input's simulated frequency, 0 when it is not simulated |
| `STSIMDI,<input>,<Hz>` | Same for a named input, Q to X; `NA` or 0 Hz stops |
| `GTSIMDI` | Returns `input,Hz,jitter mS` (`NA,...` when off) |
| `STSIMDIJIT,<mS>` | Edge timing noise, +/- mS, default 1; multiplied by the `STSIMNOISE` scale |
| `GTSIMDIJIT` | Returns the edge timing noise |

The frequency is that of the simulated input signal: with `CHANGE` there are two reports per period,
with `RISING` or `FALLING` one.

Timing: the edges follow a fixed schedule, so the average rate is exact and does not drift; each edge
is moved at random by up to +/- the jitter (limited to 45% of a half period so the edges stay in
order); `STSIMNOISE,0` removes this added jitter. The edges are made in the main loop and the report is
sent and time stamped there, as on hardware (the input interrupt only flags the change), so the reports
also carry the real main loop latency. If the loop is held up for more than a half period, the
schedule restarts from then and the edges in between are lost (on hardware several changes during a
hold up also become one report). While an input is simulated its (floating) pin is ignored. `TSIM`
shows the setting.

Main loop latency in test builds. The first version lost about 9% of the reports at 200 Hz: the RF
driver thread took up to 18 mS every 100 mS, about 3 mS for its Rev 3 level conversion (`pow()` in
double precision, then discarded, the simulated level replaces it) and up to 15 mS refreshing the front
panel RF driver page (a bare Due has no display, but the values were still formatted and written
over SPI). Test builds now skip that conversion, start with the display disabled (`DSPOFF,FALSE`
enables it) and skip the front panel value refresh while it is disabled (`RefreshAllDialogEntries`;
the page is redrawn in full when the display is enabled). Every thread now takes 1 mS or less.

Tested on a bare Due, December 1, 2026, all simulated modules running (intervals between `DIC` time
stamps, 1 mS resolution):
- `RPT,R,CHANGE`, `SRPTF,200`, no jitter: 399.8 reports/s (400 expected), 2 to 3 mS, none over 5 mS.
- `RPT,R,RISING`, `SRPTF,200`: 200.0/s, 5 mS each.
- `SRPTF,200`, `CHANGE`, jitter 1 mS: 400.2/s, mean 2.50 mS, 0 to 5 mS.
- 10 Hz: 20/s at 50 mS (jitter 0), 46 to 54 mS with jitter 2 mS; `RISING` 10 Hz: 10.0/s.
- `GDIO,R` follows the level; `SRPTF,0` and `STSIMDI,NA,0` stop the reports; `SRPTF` with no `RPT` set
  (or after `RPT,R,OFF`), `STSIMDI,A,10` and `STSIMDI,R,1000` are refused.

Example: `RPT,R,CHANGE`, `SRPTF,100`, `STSIMDIJIT,2`: about 200 `DIC,R,CHANGED` reports a second, each
up to 2 mS early or late. `SRPTF,0` stops it.

## Module selection, MIPS name and the RF QUAD (December 31, 2026)

**Module set.** Build flags in `env:dueTest` choose the simulated modules (`include/TestSim.h`
sets the defaults and rejects bad values at compile time). A flag left out takes its default, and a
flag given with no value means 1. Modules are found only at power up, so a change needs a rebuild.
A runtime command saved in flash was not used because the firmware upload erases the flash.

| Flag | Values | Default | Module |
|---|---|---|---|
| `SimRFdriver` | 0, 1 | 1 | RF driver, A 0x50 |
| `SimDCbias` | 0, 1, 2 | 2 | DC bias, A 0x52 (ch 1-8), B 0x52 (ch 9-16) |
| `SimESI` | 0, 1 | 1 | ESI, A 0x54 |
| `SimQUAD` | 0, 1, 3 | 0 | RF QUAD Rev 1 or Rev 3, B 0x50 |
| `SimElectrometer` | 0, 1 | 0 | IsolatedElectrometer, TWI1 0x20 |

`platformio.ini` lists them with `SimQUAD=1` and `SimElectrometer=1`, so the dueTest build includes a
Rev 1 QUAD and the electrometer.

**MIPS name.** `-DSimName=\"name\"` (19 characters at most) sets the default name of a TestMode
build (`MIPSdefaultName` in `src/Variants.cpp`). `SNAME` + `SAVE` still work, but the saved copy in
flash lasts only until the next upload. `TSIM` shows the name.

**RF QUAD** (`src/RFamp.cpp`, `TestMode` blocks; model in `src/TestSim.cpp`):
- EEPROM defaults from `RFA_Rev1`. Rev 3 gets the same settings as `SRFAREV3`; `simQUADfill`
  copies them, so keep it in step with `setRFArev3`. With two DC bias boards, Rev 1 resolving DC
  uses DC bias channels 9 and 10 (`DCBchan` 9), so `QSCAN` passes its checks without setup.
- `STSIMQREV,1|3` swaps in a module of the other revision with default settings (live, and in the
  EEPROM image except the mass calibration record). `GTSIMQREV` returns the live revision (0 with
  no QUAD). `SRFAREV3` also works.
- RF level: a tank at 1.000 MHz, 60 kHz bandwidth, 50 Vp-p per % drive at resonance (`SimQUADlevel`).
  Open loop follows the drive; closed loop follows the setpoint up to what 100 % drive gives.
  SWR is 1.1 at resonance and rises off it. DC 24 V; power is 1 W idle plus 60 W at 4000 Vp-p; the
  temperature rises with the power. Same filter as the real readbacks, including auto tune's -1 preset.
- Rev 3 readbacks: the poles follow the 18 bit DAC settings (resolving DC +/- pole bias, 0 when
  disabled), limited to the HV supplies, which are +/-600 V while `SDCPWR` is ON and 0 when OFF.
- Raw ADC reports (`RRFAREV3`, `GRFAPRB`) still show zero counts, and `CALRFAPS` would compute a
  meaningless calibration that the model ignores.

Tested on a bare Due, December 31, 2026, with `SimName` set to `MIPS-SIM`:
- `GNAME` returns `MIPS-SIM`; `TSIM` lists the five modules with `RF QUAD, Rev 1`.
- Closed loop 1000 and 4000 Vp-p settle to the setpoint; open loop 20 % gives 966 Vp-p at 1 MHz
  and 717 Vp-p at 1.03 MHz.
- `SRFATUNER,1` from 950 kHz: `Auto tune complete, frequency = 1000000`, no suspect warning,
  about 75 s, drive left at 25 %.
- `STSIMQREV,3`: `GRFARBADR` 32, `GRFARBBRD` 1; pole bias 10 V with resolving DC 100 V reads pole 1
  110.0 V, pole 2 -90.0 V, HV +599.8 / -600.3 V; `SDCPWR,OFF` reads 0. `STSIMQREV,2` NAKs.
- `QSCAN,1`, 21 points, on Rev 1 and Rev 3: header, 21 points, 0xAE trailer, no error. The point
  values come from the Due's real ADC on an unconnected input until the synthetic spectrum is added.
- `GFREEMEM` 27983; the RFamp thread run time is 0 mS.
- The release (`dueUSB`) firmware is identical to the build before the change apart from the
  `__TIME__` build stamp in `MIPS.cpp`.

**Synthetic spectrum** (added December 31, 2026; `SimQUADsignal` / `SimQUADadcSum` in
`src/TestSim.cpp`, hooks in `QUADscanAcquire` and `RFAacquire`):
- PFTBA peaks at 69, 131, 219, 264, 414, 502 and 614 (relative 100, 45, 50, 10, 3, 8, 2 %), each
  with its 13C isotope peak 1 amu higher (1.1 % per carbon).
- The real ADC still acquires (on an unconnected input), so the scan timing is real; the sum is
  then replaced. For `RFAACQ` the value is latched at the trigger and returned on the next call,
  as the real ADC does. `RFAACQ` needs `ADCRBINIT` first, as on hardware.
- The spectrum comes from what the firmware commands, not from the settings directly: the apex
  mass from the real RF level (inverse of `QUADupdate`), the peak width from U/V (Dawson,
  `QUADresWIDTH`), so the calibration table, `SQCRSF`, `SRDCENA`, the DC supply and Rev 1's DC bias
  channel all act as on a real system. With no resolving DC it is RF only: every ion above the low
  mass cutoff (0.706/0.908 of the set mass) passes.
- The simulated quad is 0.1 % larger than its Ro, so peaks appear 0.2 % high (614 at about 615),
  which gives the mass calibration table something to correct.
- Scale: about 3000 counts a sample at m/z 69 with Res 1, 20 count baseline, noise 2 counts plus
  1 % (times `STSIMNOISE`), limited to 4095. Transmission falls as the peak narrows.

Tested December 31, 2026, 500 samples a point (`SADCSAMPS,500`), closed loop, `SDCPWR,ON`:
- 50 to 650 by 0.5, Res 1 (1201 points, 5.0 s): peaks at 69.0, 131.5, 219.5, 264.5, 415.0, 503.0,
  615.0 (2620, 900, 1482, 323, 95, 258, 59 counts a sample), baseline 18.
- 67 to 72 by 0.05: 69.2 at 3022 with the isotope at 70.2; Res 0.5 gives 2248, narrower.
- `SRDCENA,FALSE`: RF only, steps down as the cutoff passes each peak.
- Rev 3 (`STSIMQREV,3`): 219.4 at 1506, isotope 220.4.
- `RFAACQ` at 68.5, 69.2, 100, 219.4: each call returns the previous point, 152, 2951, 20, 1491.
- The release (`dueUSB`) firmware again differs only in the `__TIME__` build stamp.

**Spectrum update** (December 31, 2026, later the same day; `src/TestSim.cpp`):
- PFTBA now has 16 lines at exact masses (31, 50, 69, 100, 119, 131, 150, 169, 181, 219, 264, 414,
  464, 502, 576, 614; 614 is at 613.965, the fluorine mass defect), with M+1 and M+2 isotopes.
- Air and water background: 14, 16, 17, 18, 28, 32, 40, 44, plus a chemical background that falls
  off with mass (about 10 counts at m/z 69).
- Peak shape: a flat top with error function edges and a small low mass tail; near the apex it
  becomes triangular and its height falls. FWHM is about 0.6 of the Dawson base width.
- Transmission falls slowly with mass (1 at 69, about 0.5 at 614), and with resolution as before.
- Noise: 2 counts electronic, ion statistics (0.5 x the square root of the ion counts) and 0.5 %.
- `STSIMSPEC,PFTBA|AIR|BOTH|NONE` (default BOTH), `GTSIMSPEC`; `STSIMSIG,0 to 100` signal gain
  (default 1), `GTSIMSIG`. Both shown by `TSIM`. They also scale the simulated electrometer.
- Use a step of about a third of the peak width or less (0.2 at Res 1), or peaks fall between points.

Tested December 31, 2026, 200 samples a point, closed loop, `SDCPWR,ON`, Res 1, step 0.2:
- 10 to 400, BOTH: 14 (60), 17 (129), 18 (428), 28 (651), 32 (194), 44 (54), 50 (75), 69.2 (2952),
  100.2 (376), 119.2 (189), 131.2 (1216), 150.2 (102), 169.2 (120), 181.2 (74), 219.4 (1215),
  264.6 (249) counts a sample, baseline 20.
- 400 to 650: 414.8 (82), 464.8 (47), 503.0 (164), 615.2 (51); with `STSIMSIG,20` 414.8 (1128),
  464.8 (550), 503.0 (2755), 577.2 (332), isotopes 1 amu up.
- m/z 69 FWHM: 0.58 amu at Res 1 (3052), 1.75 amu flat top at Res 3 (3949), 0.18 amu at Res 0.3 (1653).
- AIR only: 14, 16, 17, 18, 28, 32, 40, 44; NONE: baseline only; RF only: clipped below about 200,
  falling as the cutoff passes each line.
- `STSIMSPEC,XX`, `STSIMSIG,101` and `STSIMSIG,-1` NAK. `GFREEMEM` 37495.
- The release (`dueUSB`) firmware differs only in the `__TIME__` build stamp.

**Isolated Electrometer** (added December 31, 2026; `src/TestSimElect.cpp`, `SimElectrometer`):
- Answers at TWI1 0x20 (the `SQSEADD` default, 32), modelled on IsolatedElectrometer version 1.2.
  The hooks are in `TWI1sendCmd` / `TWI1readCmd` (`src/TWIext.cpp`), `TWI1CMD` and `TWI1SCAN`
  (`src/Serial.cpp`) and the LT trigger in `QUADelectTrigger`; only address 0x20 is routed to the
  simulation, anything else still goes to the Wire1 bus.
- Binary: 0x0B trigger, 0x09 config, 0x0A zero; reads 0x83 mode, 0x84 gain, 0x85 polarity, 0x86
  range, 0x89 trigger state, 0x8A count, 0x8B count + sum, 0x8C zero, 0xA1 ADC, 0xA2 current.
- ASCII (`TWI1CMD,32,<command>`), with the real 0x06 ACK and `0x15 ?` NAK replies: GVER, ?NAME,
  SMODE/GMODE, CONFIG, STRIG, GTRIGST, GTRIGCNT, GTRIGMIS, GCFGERR, RSUM, RADC, RCUR, SSRATE/GSRATE/
  GSRATEA, SANUMS/GANUMS, SNUMP/GNUMP, SFILTER/GFILTER, SBIAS/GBIAS, SGAIN/GGAIN (1 to 32, powers
  of 2), ZERO/GZEROST, SZERO/GZERO, SPOL/GPOL, SRNG/GRNG, SCLIP/GCLIP, ?CALF, GTWIADD, SAVE,
  RESTORE. Anything else NAKs.
- Starts in mode 2 (continuous) like the real one, so the host must send `SMODE 1`. A burst
  takes SNUMP / SSRATE + 0.2 mS; a trigger while busy is counted as missed. The burst sum is the
  QUAD spectrum at the trigger: about 1600 counts a sample per unit of signal at gain 1 (m/z 69
  at Res 1 is about 1050), times the gain, times 1000 on the pA range, limited to 4095, plus a
  2 count baseline and noise. Settings are in RAM. `TSIM` shows the mode, bursts and misses.

Tested on a bare Due, December 31, 2026 (`SNUMP 100`, `SSRATE 100000`, closed loop, Res 1):
- `TWI1CMD,32,GVER`, `GMODE` 2, `GTRIGST` IDLE; an unknown command and `SGAIN 3` NAK. `TWI1SCAN`
  shows 0x20 (a bare Due's empty Wire1 also gives false ACKs at 0x0A, 0x0F, 0x14 and so on,
  not from the simulation).
- `SQSSRC,1,ELECT` in mode 2: `QSCAN` NAKs, GERR 133.
- `SMODE 1`, `SQSETRG,1,TWI`, 60 to 75 by 0.1 (151 points, 0.5 s): peak at 69.1, 1054 a sample;
  `GTRIGCNT` up by 151, `GTRIGMIS` 0. `GQSESTAT,1` reports the timing.
- `SQSETRG,1,HW`, 210 to 225: 219.4 at 529 with the isotope at 220.5, count up by 151.
- `SGAIN 4`: the 69 peak clips at 4095.
- `SQSEINIT,1` then `RFAACQ` at 68.5, 69.2, 100, 219.4, 219.4: 0, then the previous point each
  time, 50, 1045, 3, 527 a sample.
- Timeout (`SNUMP 5000`, `SSRATE 100`, `SQSETMO,1,100`): header, no points, abort trailer 0xEB,
  GERR 134; the burst completed later with no miss.
- The release (`dueUSB`) firmware again differs only in the `__TIME__` build stamp.

Not simulated: QUADcount (`SQSSRC COUNT`), the binary set commands that carry data (0x03 to
0x08, 0x0C), and the electrometer's own flash (`SAVE` only ACKs).

## Remaining work

### 1. More simulated modules and a selectable set

Done for DC bias, RF driver and ESI (above). Still to do, using the same pattern (EEPROM image in
`simModules[]`, a `TestMode` readback block in the module):
- **Selectable set.** Done with build flags (above), December 31, 2026.
- **Readback error injection.** A test command that offsets a chosen readback, so the host's trip
  and alarm handling (DC bias supply trip, ESI current trip) can be tested.
- **More modules, in order:** Twave and ARB;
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
