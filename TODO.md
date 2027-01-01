# MIPS Project Roadmap

## Bugs
- [ ] RF driver 1 channel 2 PWM freq is 83KHz, not 50KHz
- [ ] Check RF driver 2
- [ ] CPUTEMP reads negative: about -5 C (-4.69 / -5.82) on the 1.269 dev MIPS, 2026-12-26. Not a code change (CPUtemp() in Hardware.cpp unchanged since the April 2026 fix a17f121): the sensor gives about 720 mV where the formula assumes 800 mV at 25.5 C (2.65 mV/C), and the related SAM3S datasheet gives the sensor only +-15% (+-120 mV, about +-45 C) until offset calibrated at ambient. The ADC also runs with minimum tracking time (adc_configure_timing 0), which may pull the reading low. Options:
  - [ ] Offset calibration (recommended): compare once against a known temperature, store the offset (new command plus EEPROM save, per unit)
  - [ ] Longer tracking time for the channel 15 conversion in CPUtemp(), then restore the ADC timing; test whether the reading moves
  - [ ] Or leave it and note in the manual that CPUTEMP only shows changes in temperature
- [ ] RDCBSPLY (ReportDCbiasSuppplies, DCbias.cpp), AD5593 DC bias supply readback. The board index bounds check order was fixed 2026-12-31; still open:
  - [ ] HV channel mapping: the DCbiasAD5593init comment says CH2 = +HV, CH3 = -HV; the <100 V branch reads it that way, the 250 V and 500 V branches read CH3 as + and CH2 as -. Confirm against the board schematics
  - [ ] No error check: AD5593readADC returns -1 on a failed read and the code converts it anyway (about -663 V on a 250 V board)
  - [ ] No AcquireTWI/ReleaseTWI around the reads, unlike the rest of DCbias.cpp
  - [ ] Negative rail scaling assumes the logic supply is exactly 3.3 V; CH4 measures it and could be used
  - [ ] TestMode: AD5593readADC returns 0, so RDCBSPLY prints bogus values in the simulator

## Functional tests
- [ ] Lab test the rest of the 2026-12-01 dev fixes: LOADMOD with FORCE and LOADALL (they write module EEPROM, not run on the calibrated test MIPS), board B (SAVEMOD/SAVEALL/LOADALL; the test MIPS has no modules on board B), NAK 138 on a full card, ESI gating on board B (channels 3, 4) and on a Rev 7 ESI (relay mapping changed). The read-only part passed on 2026-12-02, see Done
- [ ] Scripting: test the script pause during QSCAN on a MIPS with an RF QUAD. Procedure and ready-to-run script: `MIPS_SCRIPTING_TESTPLAN.md`, "QSCAN pause test: handoff" (`tools/scripttest/qscan_pause.py`)
- [ ] QUAD scan QUADcount source (`SQSSRC,<module>,COUNT`, compiled only): `MIPS_QUAD_SCAN_TESTPLAN.md` Part M. Needs a QUADcount on Wire1; its test pulses give a known count, so no detector is needed until M.13
- [ ] Fully test the platformIO version of MIPS

## Refactoring
- [ ] Move each module's serial commands from Serial.cpp into the module's own file (Filament is done, its commands are in Filament.cpp). Still to move:
  - [ ] DCbias (DCbias.cpp)
  - [ ] RFdriver (RFdriver.cpp)
  - [ ] ESI (ESI.cpp)
  - [ ] ARB (ARB.cpp)
  - [ ] DAC (DAC.cpp)
  - [ ] Twave (Twave.cpp)
  - [ ] Table (Table.cpp)
  - [ ] WiFi (WiFi.cpp)
  - [ ] Ethernet (ethernet.cpp)
- [ ] Then refactor and comment Serial.cpp/Serial.h
- [ ] Refactor and comment Menu.cpp/Menu.h
- [ ] Refactor and comment Dialog.cpp/Dialog.h
- [ ] Refactor and comment TWIext.cpp/TWIext.h
- [ ] Consider splitting MIPS.cpp, it is a very large file; the hardware init, main loop, and system commands could be separated
- [ ] Change all module drivers to allocate their structures when the module is found, saves RAM (the default module images are already const, 6.2 KB freed)
- [ ] ESI.cpp: cache `ESIchannel2board(chan)` in a local var in the serial command handlers that still call it several times per statement (e.g. `ValidESIvalue`, `SetESIchannel`, `GetESIchannel*`)
- [ ] ESI.cpp: replace magic calibration constants (e.g. `1.53`, `19600.0`, `1.3728`, `166.04`, `0.4`) with named constants documenting where they came from
- [ ] ESI.cpp: simplify the `esi`/`esich`/`esidata` state bookkeeping (a global working copy synced by hand across `ESI_loop`, `SaveESIsettings`, `RestoreESIsettings`, `UpdateESIdialog`), the root cause of bugs like the old `Size` copy-paste

## RF driver clock (CY22393, ClockGenerator.cpp), notes for the next hardware rev
Reviewed 2027-01-01. Left as is on purpose: the 400 kHz to 5.1 MHz range works on hundreds of fielded systems. The plan is to replace the PLL on the next RF driver rev.
- The output is PLL / divider, with a 7 bit divider (1 to 127, datasheet p.8). The PLL range is not stated directly in datasheet rev *I, but the CY22394's undivided PLL output is specified at 100 to 400 MHz and CyClocksRT works to that range, so the lowest in-spec output is 100 MHz / 127, about 787 kHz. Everything below about 790 kHz already runs the PLL out of spec.
- FindPQ (20 MHz crystal) gives: 1 MHz PLL 107 MHz, 800 kHz 85.6 MHz, 400 kHz 42.8 MHz (less than half the minimum), 200 kHz 21.4 MHz. Trouble below 400 kHz is consistent with this.
- [ ] FindPQ takes the first near-exact answer starting from the smallest divider, so it always picks the lowest PLL frequency. Searching from divider 127 down would put 787 kHz and up in spec (800 kHz at 101.6 MHz instead of 85.6 MHz).
- [ ] Loop filter (LF) is chosen from the P register value, but datasheet Table 4 is in PT (= 2(P+3)+P0, about twice P), so LF is usually too low (5.1 MHz: PT 1071 needs LF 4, the code sets 1). FAIMSclockSet forces LF = 1.
- [ ] FindPQ can return PT below the Table 4 minimum of 16 (2 MHz: PT 14).
- Below 400 kHz: even at divider 127 the PLL would be at 25.4 MHz for 200 kHz, 4x out of spec. In spec alternative without a hardware change: take the output from the 20 MHz reference (Clk*_FS = 000) through the divider, 20 MHz / D, 157 kHz minimum, fixed steps (about 2 kHz at 200 kHz, 8 kHz at 400 kHz).
- Next rev options: replace the CY22393 with a DDS, or add a /2 or /4 after the clock output.
- At 200 kHz also check the drive stage and transformer, the RF head inductance and the level detector filter ripple.
- Compile option `RFdrvLowFreq` (env `dueUSBLowFreq`, version and file name get "l"), added 2027-01-01 for the older (model 1) RF drivers: 157480 Hz to 400 kHz from the crystal (20 MHz / D, D = 51 to 127), PLL unchanged at 400 kHz and up, auto tune range unchanged (TuneMinFreq), retune refused below 400 kHz. Off in the release build (identical apart from the build stamp). Tested on the bare Due with the simulated RF driver.
  - [ ] Bench test on a real model 1 RF driver: scope the clock at 157480, 200000, 250000, 392156, 400000 Hz and across the 400 kHz switch, RF gating below 400 kHz, power cycle with a saved frequency below 400 kHz
  - Model 2 RF drivers (added 2027-01-01): the same option in the RFdriver project (env `adafruit_feather_m0_lowfreq`, version 1.6l, standard 1.6 build byte identical). MIPS with the option lets model 2 channels go below 400 kHz and reads back the board's frequency; a board without the option keeps its old frequency. Quantize logic host tested, same results as the MIPS version.
  - [ ] Bench test a model 2 RF driver with 1.6l: as the model 1 test, plus setting from MIPS (front panel knob and SRFFRQ) and the readback, and retune refused below 400 kHz over TWI
  - [ ] Settings live in the RF driver's EEPROM: a board saved below 400 kHz and moved to a MIPS without the option runs the PLL out of spec at that frequency (the standard firmware does not range check restored values). Consider clamping restored values in the standard build
  - [ ] Manual: document the option (which systems have it, fixed steps below 400 kHz, retune limit)

## Structural/maintenance
- [ ] Decide whether to add a MIPS.h, and add and track it if so
- [ ] Remove dead and commented-out code: old experiments (e.g. in WiFi_init, ethernet.cpp), ESI.cpp leftovers (the `memcpy` comment in `RestoreESIsettings`, the rev 4.1/4.2 debug override comments in `ESI_loop`)
- [ ] Audit #include order and remove redundant includes now that files are .cpp

## Documentation
- [ ] Review the scripting chapter draft (Doc/MIPS_Manual_Rev4.6_scripting_draft.docx: chapter 21, Appendix A.14, section 2.4 bullet, revision note) and merge it into Rev 4.6 or start Rev 4.7 with it
- [ ] Document the Variants.h flag combinations that are actually tested/supported

## Done
- [X] Lab test, read only part, on a MIPS with an SD card (2026-12-02; RF driver, DC bias and ESI on board A): SAVEMOD writes a file identical to the EEPROM; a bad address, board C or a FORCE option NAKs with error 2. SAVEALL saves the three modules, skips board B (board select not in use), and sends one ACK. LOADMOD NAKs before writing: an RF driver file onto the DC bias module gives error 137, a missing file 105, a bad address or option 2; every module EEPROM was read back unchanged. Note: SAVEALL overwrites earlier backups with the same names on the card (the test restored them)
- [X] Scripting (dev, 1.269): built, bench and hardware tested, 3 hour soak, manual example tested (`MIPS_SCRIPTING_TESTPLAN.md`)
- [X] ESI.cpp `ESI_loop` `if(Setpoints[b][0] != 0)` flagged as suspect: the code is correct (the positive supply's value is 0 or above, `>= 0` would always pick it), the comment now explains it (2026-12-01)
- [X] ESI.cpp `GetESIchannelMin` returns 0 on two-channel modules, so on the negative channel GHVMIN (0) is above GHVMAX (the negative limit): kept as is for host compatibility, described in manual Rev 4.6 (2026-12-01)
- [X] ESI.cpp HV relay mapping: `ESI_loop` drove Rev 7's first channel on HVNEG but the gate interrupt and gate-off code used HVPOS, and gate off used the dialog module's DAC address. One helper, `ESIhvRelay()`, now does all three with the module's own DAC address; Revs 4 and 9 unchanged (2026-12-01, dev, lab check listed above)
- [X] Serial watchdog tested on the Due (2026-12-01): `SSERWD,<s>` resets the USB port (not MIPS) after <s> seconds with no characters; traffic keeps it up. It now times from characters read and restarts the timer when enabled (it could fire early). Note: a host closing the port always resets the USB port (USBportTest, DTR drop), watchdog or not
- [X] User manual Rev 4.6 (Doc/MIPS_Manual_Rev4.6.docx): LOADMOD FORCE, LOADALL, valid EEPROM addresses, error codes 137 and 138, GHVMAX/GHVMIN on negative channels. Table of contents updated and PDF made in Word (2026-12-02)
- [X] ESI.cpp `SaveESIsettings` set `ESIarray[0]->Size` when saving board 1 (fixed: sets `esidata->Size` for either board)
- [X] ESI.cpp `ESI_ADC_Control` used `ESIarray[b]` without a guard on `b` (fixed: skips `b < 0` or a NULL module)
- [X] ESI.cpp `ESIgateChangeProcess` only checked board 0 (`brd<1`) (fixed 2026-12-01, dev: checks every board, skips a missing module. Also fixed: `SHVGATE`/`GHVGATE` and the gate-off relay code indexed past the 2 entry arrays for channels 3 and 4)
- [X] Module EEPROM / SD card commands (FILEIO.cpp, reviewed 2026-10-27, fixed 2026-12-01, dev):
  - SAVEMOD/LOADMOD/GETEEPROM/PUTEEPROM accept only `ModuleAddresses` (0x50, 0x52, 0x54, 0x56, 0x60, 0x62), check the hex parse, accept a lowercase board, and send a single NAK on a bad argument
  - LOADMOD checks the module name in the file against the EEPROM (NAK error 137), `LOADMOD,file,brd,add,FORCE` skips the check; it changes only the EEPROM, send `RESTOREM,<type>` or reboot to apply (in the command help)
  - SAVEMOD/LOADMOD/SAVEALL/GETEEPROM/PUTEEPROM restore the board select
  - SaveEEPROMtoSD checks the write count (NAK error 138), stale comment fixed
  - LOADALL inits the card once and reads each file through the directory scan; writes only present modules whose name matches; respects `UseBRDSEL`; sends a single ACK, or NAK if a write failed
- [X] Move the Filament serial commands to Filament.cpp
- [X] Add a brief architecture overview (module list, TWI address map, serial command routing)
- [X] Add the help file creator python app to this build system
- [X] Add RF amp/QUAD support for Rev 3.0 hardware (1.269; bench test status in `MIPS_QUAD_SCAN_TESTPLAN.md`)
