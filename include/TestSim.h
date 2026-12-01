// TestSim: simulated modules for TestMode builds (host software testing on a bare Arduino Due).
// See MIPS_TESTMODE_PLAN.md. Everything here exists only when TestMode is defined.
#ifndef TESTSIM_H_
#define TESTSIM_H_

#ifdef TestMode
#include <stdint.h>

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

// TSIM command: lists the simulated modules
void ReportSimModules(void);
#endif

#endif
