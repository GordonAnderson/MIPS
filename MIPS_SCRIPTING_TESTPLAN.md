# MIPS Scripting: Reference and Test Plan

Firmware: `dev` branch, 1.269 (revision note 16). Design: `MIPS_SCRIPTING_PLAN.md` (see "As built").

## Quick reference

Scripts are written in the GAACE_Script language and compiled on the PC with `gsc.py`
(`../GAACE_Script/tools`). Upload with:

```
python3 gsc.py myscript.gs --upload <port> --slot 0
```

`gsc.py` reads the syscall table (`GSYSCALLS`) and the command list (`GCMDS`) from MIPS, compiles,
and sends the script with `SCRIPTLOAD`, or `SCRIPTAPPEND` chunks and `SCRIPTCOMMIT` above 200 bytes.

| Command | Purpose |
|---|---|
| `SCRIPTLOAD,<slot>,<hex>[,<hash>]` | Load a compiled script; allocates the slot on first use. Left stopped. |
| `SCRIPTAPPEND,<slot>,<offset>,<hex>` / `SCRIPTCOMMIT,<slot>,<bytes>[,<hash>]` | Chunked load. |
| `STHRDENA,Script0,TRUE\|FALSE` | Start or stop slot 0 (`Script1` for slot 1). |
| `STENA,Script0,TRUE\|FALSE` / `GTENA,Script0` / `STINT,Script0,<ms>` / `GTINT,Script0` | The GAACE_Core names, as on the gateway (the MIPS app's device script dialog uses them): start or stop, running state (TRUE or FALSE), interval. |
| `STHRDINT,Script0,<ms>` | Run interval, 1 to 10000 ms (default 1000). |
| `RUNNOW,Script0` | Run once now (thread must be enabled). |
| `SCRIPTSTOP` | Stop all scripts. |
| `SCRIPTFREE,<slot>` | Stop the slot and release its memory. |
| `GSCRIPTST,<slot>` | `TRUE\|FALSE,<status>`: loaded, last VM status (1 = finished, 8 = step limit). |
| `GSCRIPTERR,<slot>` | `<NAK count>,<last error code>,<last NAKed command>`. |
| `GSCRIPTVAR,<slot>,<var>` | A variable as `<int>,<float>`. |
| `GSCRIPTLIMITS` | `2,2048,32,16,32`: slots, bytes per slot, stack, variables, max syscalls. |
| `GSYSCALLS` | The syscall table and its hash. |
| `SCRIPTSAVE,<slot>` / `SCRIPTRESTORE,<slot>` / `SCRIPTERASE,<slot>` | SD card `SCRIPT<n>.BIN`. Restore leaves it stopped. |
| `SAUTORUN,<slot>,TRUE\|FALSE` / `GAUTORUN,<slot>` | Load and start the saved script at power up. Hold the knob at power up to skip. |
| `GFREEMEM` | Free RAM in bytes. |

Running: each run starts at the top of the script and must finish within 500 VM steps; variables
declared with `var` keep their values between runs. Scripts run only from the main loop, so they
pause during table mode, a QUAD scan or any long command, and run again afterwards.

`cmd("NAME", args...)` runs any MIPS command except the denied ones (below) and returns the reply
number, 1 for a bare ACK, 1/0 for TRUE/FALSE, 0 for a NAK. `cmdf()` returns a float. Fixed text
arguments go in the name: `cmd("SDIO,A", 1)`, `cmd("SDCBONEOFF,TRUE")`. A CMDbool set takes 1/0.

Syscalls (ids are fixed, new ones are only added at the end):

| id | Syscall | Returns |
|---|---|---|
| 0 | `millis()` | ms since power up |
| 1 | `adc_read(ch)` | controller ADC 0 to 3, counts |
| 2 | `dio_read(ch)` | DIO 0 to 23 = A to X (inputs 16 to 23 = Q to X), 0 or 1 |
| 3 | `dio_write(ch, level)` | output 0 to 15 = A to P; 1 if set |
| 4 | `dcb_read(ch)` | DC bias setpoint, V (float), as GDCB. For the readback use `cmdf("GDCBV", ch)` |
| 5 / 6 | `rf_vpp_p(ch)` / `rf_vpp_n(ch)` | RF level, Vp-p (float) |
| 7 / 8 | `esi_read(ch)` / `esi_current(ch)` | ESI readback V / current mA (float) |
| 9 / 10 | `print_int(v)` / `print_float(v)` | prints `SCRIPT<slot>,<value>` to the host |
| 11 | `dcb_write(ch, v)` | sets the DC bias setpoint, V, as SDCB; 1 if set, 0 if NAKed. `v` may be an int or a float |

`print_float` expects a float value (a float variable or expression). Each `cmd()` or readback
syscall takes about 0.25 ms (the command runs and its reply is converted), so a script with 50 of
them holds the main loop about 13 ms per run.

Denied commands (NAK to the script, never run): QSCAN, TWITALK, TWI1TALK, MPLAY, MRECORD, MSTOP,
DELAY, ADCTRIG, SMOD, STBLDAT, PSEGMENTS, GET, PUT, LOADIMAGE, ENTEST, POWER, SRADDRESS, RESET, FORMAT,
WEEPROM, PUTEEPROM, LOADALL, LOADMOD, DEL, the interactive calibrations (CAL4P3, CALDCBCCH, CALDCBCUR,
CALFIL, CALRFAPS, CDCBCH, CDCBCHS, CDCBOFF, FPGACAL, RFPWLC), GSYSCALLS, SAUTORUN, GAUTORUN, and every
command starting with SCRIPT or GSCRIPT.

## Bench tests, bare Due, dueTest build (December 1, 2026)

All passed. Scripts in the session scratchpad (`rt.py`, `soak.py`); the simulated modules are the
TestMode RF driver, ESI and two DC bias boards.

| Test | Result |
|---|---|
| Free RAM, no slot / one / two / after SCRIPTFREE | 39,919 / 37,391 / 34,863 / 39,919 bytes (2,528 per slot) |
| 30 load and free cycles | Free RAM unchanged |
| Bad slot, wrong hash, odd hex, bad hex character, commit with no slot, append past 2048 | NAK; a failed first load leaves no slot |
| `gsc.py --upload`, 161 bytes | Single SCRIPTLOAD, hash checked |
| `gsc.py --upload`, 1,125 bytes | 6 SCRIPTAPPEND + SCRIPTCOMMIT, runs |
| Syscalls and `cmd()` / `cmdf()` | Readbacks follow the simulated modules; `var` persists between runs |
| Line command from a script (SDCBALL, GESIKNEE,1,POS) | Works |
| Unknown, denied (RESET, MPLAY, SCRIPTFREE), bad channel, wrong argument count | 6 NAKs counted in GSCRIPTERR, nothing run |
| Endless loop | Stops at the step limit (status 8) every run, host answers normally |
| Host set/read pairs for 20 s, a third sent in two pieces, script every 10 ms with SDCB, GDCB and a line command | 730 pairs, 0 wrong, 0 script NAKs |
| Soak, 30 min, both slots (10 ms and 50 ms) and continuous host traffic | 98,974 host pairs, 0 wrong; 180,196 and 36,033 script runs, 0 NAKs; no reset; free RAM unchanged (34,663) |
| SCRIPTSAVE / SAUTORUN with no SD card | NAK, error 102 |
| Release build | Builds; 9.3 KB flash, 172 bytes static RAM |

Notes:
- Free RAM drops 200 bytes once, the first time a float is formatted (newlib keeps buffers for
  `%g`); after that load and free cycles return to the same value.
- On the bare Due the front panel button pin floats, and with the display off its interrupt prints
  `Button pressed.` at random. Not related to scripting; the test scripts filter it.

## Hardware tests, MIPS with SD card (December 2, 2026)

System: 1.269-dev release build (`dueUSB`), two RF driver channels, two DC bias boards (8 channels),
one ESI channel, SD card. Test values kept at 5 V or less, all outputs back to 0 afterwards. Scripts
`hw1.py` to `hw3.py` in the session scratchpad.

| Test | Result |
|---|---|
| SCRIPTSAVE, SCRIPTFREE, SCRIPTRESTORE | Restored loaded and stopped, interval 200 from the file, runs 5 times a second when enabled; free RAM back to baseline after SCRIPTFREE |
| SCRIPTERASE then SCRIPTRESTORE | NAK 105, the loaded script stays in RAM |
| SAUTORUN with no saved file | NAK |
| Stale script (syscall hash changed in the file, written with GET/PUT) | SCRIPTRESTORE NAK 2, no slot allocated |
| File with a bad header | SCRIPTRESTORE NAK 121 |
| Autorun after a reset, slot 0 good, slot 1 stale | Slot 0 loaded and running at its saved 200 ms; slot 1 not loaded, "Script autorun failed" logged |
| Main power cycled, autorun on (slot 0, 500 ms) | Slot 0 loaded and running at 500 ms, no log error. The controller stays on USB power, so MIPS restarts in software when main power returns; autorun runs in that start up |
| Main power cycled holding the knob (released when asked, the start up screen waits for it) | No script loaded, no script thread, "Script autorun skipped, knob held at power up" logged, autorun still set for the next power up |
| Table mode, script setting DC bias 2 every 10 ms | Script paused while the table was armed and while it ran, resumed after; table 2.01 s with and without the script |
| Syscalls against the host commands | dcb_write/dcb_read, GDCBV (once settled), rf_vpp_p/n, esi_read/current, adc_read, dio_read, dio_write all match; no NAKs |
| Free RAM, all modules, two slots loaded | 36,295 bytes |
| Soak, 30 min: slot 0 every 10 ms (SDCB 1 at 0 to 4.9 V, GDCB, GESIKNEE line command), slot 1 every 50 ms (readback syscalls), host SDCB/GDCB 2 pairs, a third sent in two pieces | 3,694 host pairs, 0 wrong; 180,185 and 36,032 script runs, 0 NAKs; no reset; free RAM unchanged (37,303). The host rate was low because the test's reply wait timed out on values not ending in 0; every reply was still checked |
| Soak, 3 hours, same scripts and host traffic, test reply wait fixed | 527,557 host pairs (about 49 per second), 0 wrong; 1,075,986 and 215,404 script runs, 0 NAKs; no reset (up 181.6 min, TWI resets 0); free RAM unchanged (37,303); all DC bias outputs 0 and autorun FALSE afterwards |
| Manual example (chapter 21.7, `dcbwatch.gs`), loaded with `gsc.py --upload`, every 100 ms | As written (10 V threshold): 98 bytes, single SCRIPTLOAD; `SCRIPT0,100`, `200`, `300` about 10 s apart; output A off at 0 V and 5 V; no NAKs, status 1. Copy with a 3.0 V threshold (test values kept at 5 V or less): output A off at 0 V and 2 V, on at 4 V and 5 V. A `SCRIPT0,<n>` line can arrive before a command's reply, so host programs skip lines starting with `SCRIPT` (added to the manual) |

Found and fixed: `DIR` lost 48 bytes of RAM per file listed on every call (480 bytes with 10 files),
as did `MLIST`, the front panel macro list and the recursive delete; each directory entry is now
closed (revision note 20). Seen, not scripting related: commands sent in the first second after a
table's `TBLCMPLT` are answered together about 1 s later (table mode exit), none are lost.
QSCAN not tested: no QUAD on this system; QSCAN blocks the main loop like a table, so scripts pause
the same way.

## Hardware test procedures

Done on December 2, 2026 (results above) except QSCAN (no QUAD on that system; see "QSCAN pause test: handoff" below). Item 7 was a 3 hour
soak.

1. **SD save and restore.** Load a script, `STHRDINT,Script0,200`, `SCRIPTSAVE,0`, `SCRIPTFREE,0`,
   `SCRIPTRESTORE,0`: loaded and stopped, `THREADS` shows interval 200; it runs after `STHRDENA`.
   `SCRIPTERASE,0` then `SCRIPTRESTORE,0` NAKs (105).
2. **Autorun.** `SCRIPTSAVE,0`, `SAUTORUN,0,TRUE`, `GAUTORUN,0` is TRUE; power cycle: Script0 runs on
   its own at the saved interval. `SAUTORUN,0,FALSE`, power cycle: nothing loaded, `GFREEMEM` as at boot.
3. **Safe boot.** With autorun on, hold the knob while powering up: no script loads (log message
   "Script autorun skipped").
4. **Stale script.** A saved script compiled against a different syscall table is refused by
   `SCRIPTRESTORE` (NAK 2) and by autorun (log message).
5. **Table mode and QUAD scan.** A script setting a DC bias channel every 10 ms: while a table runs
   (`SMOD,TBL`) or a `QSCAN` runs, the channel is not changed by the script and the table/scan timing
   is unchanged; the script resumes afterwards.
6. **Real modules.** `dcb_read`, `rf_vpp_p/n`, `esi_read/current`, `dio_write` and `adc_read` against
   the host commands on a full system; `GFREEMEM` with all modules installed and two slots loaded.
7. **Long run.** Two scripts running for several hours alongside the host application.

## QSCAN pause test: handoff

The one hardware test still open (item 5, QUAD scan half). It needs a MIPS with an RF QUAD module, not a
working mass spectrometer: no vacuum, ion signal or tuned rods. Everything needed is in this repo and
GAACE_Script; nothing depends on an earlier session.

**Set up the PC.** Clone GAACE_Script next to this repo (`../GAACE_Script`, the compiler is
`../GAACE_Script/tools/gsc.py`; or set `GSC=/path/to/gsc.py`). Install pyserial (`pip install pyserial`;
if Python reports that the `serial` module is not pyserial, `pip uninstall serial` first). Build and load
the `dev` branch, `dueUSB` environment (1.269-dev, `GVER` ends in `-dev`). Close every other program that
has the MIPS port open.

**Before enabling RF, ask the operator** what load is connected (RF head with or without rods) and what
RF level and m/z range are safe. The test never turns the RF on; the operator does (`SRFAENA,<module>,ON`).
Keep the scan short (about 1 to 5 s) and at a low m/z.

**What QSCAN needs** (`QUADscanGo`, `src/QUADscan.cpp`); otherwise it NAKs and `GERR` says why:
- the RF QUAD module enabled (error 127) and main power on (error 128);
- a resolving DC source: always there on a Rev 3 QUAD; a Rev 1 or 2 QUAD needs its resolving DC assigned to a
  DC bias channel;
- start, stop and step that give a valid scan inside the SRFAMZMIN/SRFAMZMAX limits (error 129), not too many
  points, and inside the mass calibration table.

**Run it** from `tools/scripttest`:

```
python3 qscan_pause.py <port> <module> <start m/z> <stop m/z> [step, default 1] [dwell ms, default 10]
python3 qscan_pause.py /dev/cu.usbmodem13201 1 100 200 1 10      # 101 points, about 1 to 2 s
```

The script reads and later restores the QUAD scan settings (start, stop, step, dwell, number of scans,
ADC acquire, framing), and refuses to run if script slot 0 is in use. It sets one scan with no acquisition
and no framing, so QSCAN streams nothing; a `GVER` sent behind it is answered when the scan ends, which
times the scan. It then:
1. times a scan with no script running;
2. loads `qscan_pause.gs` into slot 0 with `gsc.py --upload` and runs it every 10 ms. The script counts its
   runs (variable 0) and records the longest time between two runs (variable 2);
3. times a scan with the script running, then reads the variables;
4. stops and frees slot 0 and restores the scan settings, whatever happened. The RF enable is left as the
   operator set it.

**Pass criteria** (the script prints PASS or FAIL for each):
- before the scan the longest gap is under 100 ms (the script runs normally);
- after the scan the longest gap is at least 80% of the scan time (the script did not run during it);
- at least 50 runs in the second after the scan (it resumed);
- the scan time with the script is within 5% (or 100 ms) of the time without it.

Optional, for a Rev 1 or 2 QUAD with a DC bias channel, or any spare DC bias channel: the original form of
item 5, a script setting that channel every 10 ms (`dcb_write`, 5 V or less), whose value must not change
during the scan.

**Record the result** in the hardware results table above and tick the item in `TODO.md`. Test helpers:
`tools/scripttest/mipsio.py` (open with retry, because closing the port resets the MIPS USB port; send,
read, timed reply).
