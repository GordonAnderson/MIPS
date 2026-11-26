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

// TSIM command: lists the simulated modules
void ReportSimModules(void);
#endif

#endif
