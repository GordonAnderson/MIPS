# MIPS Device Scripting: Implementation Plan

Status: planned, not started (November 26, 2026). Nothing in the firmware has been changed for this yet.

## Goal

Let a host download small control scripts to MIPS and run them on the controller, using the
GAACE_Script bytecode VM, the same way USBrepeater does. Scripts can call existing MIPS commands,
call fast built-in functions (syscalls), loop and make decisions, without a PC in the loop.

## Decisions made

- **2 script slots.**
- **Scripts are saved to the SD card** and can be reloaded at boot.
- Built behind a build flag in `include/Variants.h`, default off until proven.

Still to decide when work starts: code buffer size per slot (1 KB or 2 KB suggested), the syscall
list, and the final deny list of commands a script may not call.

## Reference projects

- `../GAACE_Script`: the VM core (`src/GAACEScript.{h,cpp}`), hex decode (`src/GAACEScriptHex.*`),
  the GAACE_Core-based runtime (`src/GAACEScriptRuntime.*`), the host compiler `tools/gsc.py`, and
  `README.md`, `tools/README.md`, `WORKFLOW.md`, `TODO.md`.
- `../USBrepeater`: a working integration. See `src/USBrepeater.cpp` for the syscall table
  (`scriptSyscalls[]`, `registerSyscalls()`), the device bridge (Section 6e), flash persistence with
  the syscall hash check (Section 6b, `SCRIPTSAVE`/`SCRIPTRESTORE`), and the boot-time restore in
  `setup()`.

## How GAACE_Script works (summary)

- A fixed-size VM per script: 32-entry stack, 16 variables, no heap, core under 1 KB.
- Scripts are compiled on the PC by `gsc.py` (C-like language: int/float, if/else, bounded while)
  and sent as hex with `SCRIPTLOAD,<slot>,<hex>[,<hash>]`, or in chunks with `SCRIPTAPPEND` and
  `SCRIPTCOMMIT` for larger scripts. `gsc.py --upload` picks the method automatically.
- A script reaches the device three ways:
  - `cmd("NAME", args)` / `cmdf(...)`: run any existing command and get its numeric reply.
  - Syscalls: C++ functions the project registers in one table; the table has a hash and a load is
    refused if the script was compiled against a different table.
  - `device()` / `dcmd()`: commands to other instruments through a project bridge (not needed for
    MIPS at first).
- Each slot is a thread; each tick runs at most `maxSteps` VM steps, so a script cannot hang the
  firmware. Status `VM_WAITING` lets a syscall pause the script until a result arrives.

## Why the standard runtime cannot be used as is

- The VM core is plain C++ with no board code, and builds for SAMD21 already; it will build for the
  Due (SAM3X8E).
- `GAACEScriptRuntime` is built on GAACE_Core's `commandProcessor`, its `Command` table format, and
  `executeLine()`, which runs a command line in isolation. MIPS has its own command processor:
  - `ProcessCommand()` (`src/Serial.cpp`, around line 2319) is a state machine with its state in
    static variables.
  - It reads tokens from one global 4 KB ring buffer, `RB` (`include/Serial.h`), via `GetToken()`.
  - Replies go to the `Stream *serial` pointer (`src/Serial.cpp`, line 47).
  - Macro playback (`MacroPlay`, `src/Serial.cpp` around line 2788) already runs commands by
    pushing them into `RB`, shared with host input.
- MIPS's `lib/ArduinoThread` has a virtual `run()`, `enabled`, and `setName()`, so a slot can be a
  `Thread` subclass on the existing `control` ThreadController.

So MIPS needs its own runtime layer on top of the VM core. That is the main work and the main risk.

## Plan

### Phase 0: decisions
Slot code buffer size, syscall list, deny list, build flag name (for example `MIPSscript`).

### Phase 1: VM core
- Copy `GAACEScript.{h,cpp}` and `GAACEScriptHex.{h,cpp}` from a tagged GAACE_Script version into
  `lib/GAACE_Script/` (pinned copy, so upstream changes cannot change MIPS without review).
- Build for the Due; run GAACE_Script's native tests (`pio test -e native` in that repo) on the
  same version.

### Phase 2: MIPS runtime, `src/MIPSScript.cpp`
- Two slot objects, each a `Thread` subclass named `Script0`, `Script1`, added to `control`, created
  disabled.
- Start, stop and interval use the existing MIPS thread commands `STHRDENA,Script0,TRUE|FALSE` and
  `STHRDINT,Script0,<ms>`, as USBrepeater uses GAACE_Core's thread commands.
- New commands in the MIPS command table format:
  - `SCRIPTLOAD,<slot>,<hex>[,<hash>]`, `SCRIPTAPPEND,<slot>,<offset>,<hexchunk>`,
    `SCRIPTCOMMIT,<slot>,<totalLen>[,<hash>]`: same behavior and replies as GAACE_Script.
  - `GSCRIPTLIMITS`, `GSCRIPTST,<slot>`, `GSCRIPTVAR,<slot>,<var>`, `GSYSCALLS`: same formats as
    GAACE_Script so `gsc.py` works unchanged.
  - `SCRIPTSTOP`: stop every script at once.
- Note: MIPS `CMDfunctionStr` passes at most 2 string args and `CMDfunctionLine` reads tokens from
  the ring buffer, so the 3 to 4 argument commands use `CMDfunctionLine`. Check the hex argument
  length against the ring buffer and token limits; use `SCRIPTAPPEND` chunks if needed.

### Phase 3: the `cmd()` bridge (highest risk)
- Run a script command only when the host parser is idle: `ProcessCommand()` is in its `PCcmd`
  state and `RB` holds no partial command line. Otherwise the script waits (`VM_WAITING`) and
  retries next tick.
- To run it: save `RB`, load the script's command line into it, point `serial` at a capture
  stream, call `ProcessCommand()` until the line is consumed, restore `RB` and `serial`, parse the
  ACK/NAK and the reply value for the script.
- Deny list (NAK to the script, never executed):
  - blocking or long-running: `QSCAN`, `TWITALK`, `TWI1TALK`, `MPLAY`, `DELAY`, `ADCTRIG`;
  - reset or erase: `RESET`, `FORMAT`, `WEEPROM`, `PUTEEPROM`, `LOADALL`, `LOADMOD`;
  - interactive calibration routines that wait for typed input (about 29 places use
    `UserInput`/`serial->read()`), for example `CALRFAPS`, `CAL4P3`, `CDCBCH`, `CALFIL`;
  - the script commands themselves.
- Prefer an allow list later if the deny list proves hard to keep complete.

### Phase 4: syscalls
Fast paths that avoid the command parser: `millis()`, controller ADC read, digital input read,
digital output write, DC bias readback, print to host. Append-only table (the hash changes if
entries are reordered).

### Phase 5: SD card persistence (required)
- `SCRIPTSAVE,<slot>` / `SCRIPTRESTORE,<slot>`: one file per slot on the SD card (for example
  `SCRIPT0.BIN`) holding the code buffer, length, syscall hash, interval and enable state, as
  USBrepeater does on flash.
- Optional run at boot (`SAUTORUN,TRUE|FALSE`, saved with `SAVE`). Restore refuses a script whose
  syscall hash no longer matches the firmware.
- Safe-boot bypass so a bad saved script cannot lock the system: autorun off by command, and a
  front panel way to skip it at power up.
- Use the existing SD file code (`src/FILEIO.cpp`, `SAVE`/macro files) and check SD access is not
  done from an ISR.

### Phase 6: host tools
- Test `gsc.py --upload` against MIPS: ACK (0x06) and NAK (0x15) match, but check the `GCMDS`
  output (MIPS prints one command per line) and the `GSYSCALLS`/`GSCRIPTST` formats.
- Save the MIPS syscall table (`gsc.py --list-syscalls ... --save-syscalls mips.json`) for offline
  compiling. MIPS host app integration follows GAACE_Script's `MIPS_HOST_APP_INTEGRATION.md`.

### Phase 7: test and document
- Hardware tests:
  - script loop running while the host sends commands continuously;
  - script `cmd()` during QUAD scan and table mode (must be refused or deferred);
  - SCRIPTSAVE, power cycle, autorun, and safe-boot bypass;
  - long run (hours);
  - free RAM with all modules present.
- Docs: a scripting chapter in the MIPS manual and a test plan file in this repo.

Estimate: about 600 to 900 lines of firmware plus tests. Phases 1 to 3 give a usable first
version; build and prove those behind the flag before adding syscalls and SD persistence.

## Risks

### High
- **Shared command processor.** If a script ran a command while the host was part way through
  sending one, both could be corrupted, because `ProcessCommand()` state is static and `RB` is
  shared. Mitigation: the idle gate plus save and restore of `RB` (Phase 3). The more robust
  alternative is to change `ProcessCommand()` to take a context (ring buffer and state), but that
  touches every command path. This is the part needing the most review and testing.

### Medium
- **Blocking or interactive commands.** A script calling one would stall MIPS or wait for input
  that never comes. The deny list must be complete and kept up to date as commands are added.
- **Timing.** Script commands run in the main loop alongside the DC bias loop, ESI, RF and other
  threads; one command can take milliseconds over TWI. Mitigation: scripts off by default, the step
  limit per tick, sensible intervals. Check QUAD scan and table mode timing.
- **Unattended high voltage.** A script can set HV outputs with no host watching, and autorun makes
  that persist across power cycles. Mitigation: `SCRIPTSTOP`, the safe-boot bypass, and stopping
  scripts when a table or scan starts.
- **RAM.** The Due has 96 KB; about 26 KB is static (bss) and modules allocate more at startup. Each
  slot costs its code buffer plus about 1 KB. Two slots of 2 KB are fine, but measure free memory
  with all modules installed.

### Low
- **Output leaking to the host.** Two places write to `SerialUSB` directly instead of `serial`
  (`src/Serial.cpp`, `src/ethernet.cpp`); check they cannot run from a script command.
- **Host tool compatibility.** `GCMDS` and reply format differences; found and fixed in Phase 6.
- **Library drift.** Avoided by the pinned copy in `lib/`.
- **Flash.** About 122 KB free (firmware is about 390 KB of 512 KB); VM plus runtime should need
  about 15 to 20 KB.
