# MIPS Project Roadmap

## Bugs
- [ ] RF driver 1 channel 2 PWM freq is 83KHz, not 50KHz
- [ ] Check RF driver 2

## Functional tests
- [ ] Lab test the 2026-12-01 dev fixes on a MIPS with an SD card: SAVEMOD/LOADMOD (name match, FORCE, NAK 137), SAVEALL/LOADALL (board B, skipped modules, single ACK), NAK 138 on a full card, ESI gating on board B (channels 3, 4), and gating on a Rev 7 ESI (relay mapping changed). Tested only on the simulated Due without a card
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

## Structural/maintenance
- [ ] Decide whether to add a MIPS.h, and add and track it if so
- [ ] Remove dead and commented-out code: old experiments (e.g. in WiFi_init, ethernet.cpp), ESI.cpp leftovers (the `memcpy` comment in `RestoreESIsettings`, the rev 4.1/4.2 debug override comments in `ESI_loop`)
- [ ] Audit #include order and remove redundant includes now that files are .cpp

## Documentation
- [ ] Document the Variants.h flag combinations that are actually tested/supported

## Done
- [X] ESI.cpp `ESI_loop` `if(Setpoints[b][0] != 0)` flagged as suspect: the code is correct (the positive supply's value is 0 or above, `>= 0` would always pick it), the comment now explains it (2026-12-01)
- [X] ESI.cpp `GetESIchannelMin` returns 0 on two-channel modules, so on the negative channel GHVMIN (0) is above GHVMAX (the negative limit): kept as is for host compatibility, described in manual Rev 4.6 (2026-12-01)
- [X] ESI.cpp HV relay mapping: `ESI_loop` drove Rev 7's first channel on HVNEG but the gate interrupt and gate-off code used HVPOS, and gate off used the dialog module's DAC address. One helper, `ESIhvRelay()`, now does all three with the module's own DAC address; Revs 4 and 9 unchanged (2026-12-01, dev, lab check listed above)
- [X] Serial watchdog tested on the Due (2026-12-01): `SSERWD,<s>` resets the USB port (not MIPS) after <s> seconds with no characters; traffic keeps it up. It now times from characters read and restarts the timer when enabled (it could fire early). Note: a host closing the port always resets the USB port (USBportTest, DTR drop), watchdog or not
- [X] User manual Rev 4.6 (Doc/MIPS_Manual_Rev4.6.docx): LOADMOD FORCE, LOADALL, valid EEPROM addresses, error codes 137 and 138, GHVMAX/GHVMIN on negative channels. PDF and table of contents still to update in Word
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
