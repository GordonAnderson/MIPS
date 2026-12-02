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

## Hardware tests still to run (need a MIPS)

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
