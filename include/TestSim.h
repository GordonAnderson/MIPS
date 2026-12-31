// TestSim: simulated modules for TestMode builds (host software testing on a bare Arduino Due).
// See MIPS_TESTMODE_PLAN.md. Everything here exists only when TestMode is defined.
#ifndef TESTSIM_H_
#define TESTSIM_H_

#ifdef TestMode
#include <stdint.h>

// Simulated module set, chosen with build flags in env:dueTest (platformio.ini). Leaving a flag out
// gives the default below; a flag given with no value (-DSimESI) means 1.
//   SimRFdriver      0 or 1, RF driver at board A 0x50
//   SimDCbias        0, 1 or 2 DC bias boards, A 0x52 (ch 1-8) and B 0x52 (ch 9-16)
//   SimESI           0 or 1, ESI at board A 0x54
//   SimQUAD          0 = none, 1 or 3 = RF QUAD Rev 1 or Rev 3 at board B 0x50 (STSIMQREV changes it)
//   SimElectrometer  0 or 1, IsolatedElectrometer on TWI1 (Wire1) at 0x20, reads the QUAD spectrum
//   SimName          default MIPS name, a quoted string, e.g. -DSimName=\"MIPS-SIM\"
#ifndef SimRFdriver
#define SimRFdriver 1
#endif
#ifndef SimDCbias
#define SimDCbias 2
#endif
#ifndef SimESI
#define SimESI 1
#endif
#ifndef SimQUAD
#define SimQUAD 0
#endif
#ifndef SimElectrometer
#define SimElectrometer 0
#endif
#define SIM_QUAD_BRD    1       // The simulated QUAD is on board B
#define SIM_ELECT_ADDR  0x20    // Simulated electrometer TWI1 address, the SQSEADD default (32)
#if (SimRFdriver < 0) || (SimRFdriver > 1)
#error "SimRFdriver must be 0 or 1"
#endif
#if (SimDCbias < 0) || (SimDCbias > 2)
#error "SimDCbias must be 0, 1 or 2"
#endif
#if (SimESI < 0) || (SimESI > 1)
#error "SimESI must be 0 or 1"
#endif
#if (SimQUAD != 0) && (SimQUAD != 1) && (SimQUAD != 3)
#error "SimQUAD must be 0, 1 or 3"
#endif
#if (SimElectrometer < 0) || (SimElectrometer > 1)
#error "SimElectrometer must be 0 or 1"
#endif

// Simulated module EEPROMs. Return the same codes as the real functions: 0 = OK, 2 = no device
// at that board and address (the TWI NACK code).
int  SimReadEEPROM(void *dst, uint16_t dadr, uint16_t address, uint16_t count);
int  SimWriteEEPROM(const void *src, uint16_t dadr, uint16_t address, uint16_t count);

// RF driver model, model 1 boards. Returns the RF level in Vp-p for a drive level (%) and
// frequency (Hz); a resonance at SIM_RF_F0 gives auto-tune a peak to find.
float SimRFlevel(float drive, int freq);
// RF head power in watts for a drive level (%)
float SimRFpower(float drive);

// Readback noise: a random value in +/- amplitude * SimNoiseScale. SimNoiseScale is set with
// STSIMNOISE (0 = no noise, exact readbacks; 1 = normal, the default).
extern float SimNoiseScale;
float SimNoise(float amplitude);

// Simulated digital input: a square wave on one input, Q to X, processed as if the input pin changed
// (RPT / DIC reports, the change flag, mirroring). Edge times are periodic with a random shift of up to
// +/- SimDIjitter mS, times SimNoiseScale.
extern float SimDIjitter;
void SimDItask(void);                        // Called from the main loop, makes the scheduled edges
bool SimDIactive(int i);                     // True if input i (0 = Q ... 7 = X) is simulated
int  SimDIlevel(int i);                      // The simulated level of input i
void SetSimDI(char *input, char *freq);      // STSIMDI,input,Hz (NA or 0 Hz stops)
void GetSimDI(void);                         // GTSIMDI, returns input,Hz,jitter mS
// The input most recently enabled with RPT (0 = Q ... 7 = X), -1 if none. Set in DIOreportMonitor.
extern int SimRPTinput;
void SetSimRPTfreq(char *freq);              // SRPTF,Hz: simulate the RPT input at Hz, 0 stops
void GetSimRPTfreq(void);                    // GRPTF, returns the RPT input's simulated Hz

// RF QUAD model. Level in Vp-p for a drive level (%) and frequency (Hz), with a resonance at
// SIM_QUAD_F0 for auto tune (RFAAT) to find; SWR is lowest at the resonance.
float SimQUADlevel(float drive, int freq);
float SimQUADswr(int freq);
// Synthetic PFTBA spectrum (SimQUAD builds only): the relative ion signal for QUAD board b at its
// present RF and resolving DC, and the matching ADC sum over the given number of samples.
float SimQUADsignal(int b);
int   SimQUADadcSum(int b, int samples);
// Spectrum selection, STSIMSPEC,PFTBA|AIR|BOTH|NONE (default BOTH), and the signal gain,
// STSIMSIG,0 to 100 (default 1). GTSIMSPEC / GTSIMSIG return them.
#define SIM_SPEC_PFTBA 1
#define SIM_SPEC_AIR   2
void  SetSimSpectrum(char *spec);
void  GetSimSpectrum(void);
void  SetSimSigGain(char *gain);
void  GetSimSigGain(void);
void  SetSimQUADrev(int rev);               // STSIMQREV,1|3: swap the simulated QUAD for a Rev 1 or Rev 3 module
void  GetSimQUADrev(void);                   // GTSIMQREV, returns the QUAD revision, 0 if there is no QUAD

// Simulated IsolatedElectrometer (SimElectrometer builds only, src/TestSimElect.cpp). The TWI1 helpers,
// TWI1CMD and TWI1SCAN route its address here instead of to Wire1; anything else still goes to the bus.
bool SimElectPresent(uint8_t add);                           // True for the simulated electrometer's address
bool SimElectSend(uint8_t cmd);                              // Binary command byte, TWI1sendCmd
bool SimElectRead(uint8_t cmd, uint8_t *buf, int n);         // Binary read, TWI1readCmd
void SimElectLine(const char *line);                         // ASCII command line (TWI1CMD), the reply goes to the host
void SimElectHWtrigger(void);                                // LT trigger pulse (SQSETRG HW)
void SimElectReport(void);                                   // TSIM lines

// TSIM command: lists the simulated modules
void ReportSimModules(void);
#endif

#endif
