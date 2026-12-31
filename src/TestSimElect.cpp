// TestSimElect: a simulated IsolatedElectrometer for TestMode builds (SimElectrometer)
//
// The IsolatedElectrometer (Products/MIPS/platformIO/IsolatedElectrometer, version 1.2) sits on
// TWI1 (Wire1) at 0x20 and is the ELECT acquisition source for the QUAD scan (SQSSRC,<module>,ELECT).
// This file answers for it, so the scan and the host software can be tested on a bare Due:
//   - the binary commands the QUAD scan uses, through TWI1sendCmd / TWI1readCmd (TWIext.cpp):
//       0x0B trigger, 0x09 config, 0x0A zero; reads 0x83 mode, 0x84 gain, 0x85 polarity,
//       0x86 range, 0x89 trigger state, 0x8A count, 0x8B count + burst sum, 0x8C zero,
//       0xA1 ADC, 0xA2 current
//   - the ASCII command set the host sends with TWI1CMD,32,<command> (TWI1scmd in Serial.cpp),
//     with the same ACK (0x06) and NAK (0x15 ?) replies
//   - the LT hardware trigger (SQSETRG HW), from QUADelectTrigger
//   - TWI1SCAN shows the address
// A triggered burst (mode 1) takes SNUMP / SSRATE plus 0.2 mS, like the real one, so the scan's
// completion poll and the GQSESTAT timing work. The burst sum is the QUAD spectrum (SimQUADsignal)
// at the moment of the trigger: about 1600 counts a sample per unit of signal at gain 1 (m/z 69 at
// Res 1 is about 1000), times the gain, times 1000 on the pA range, limited to 4095, plus a 2 count
// baseline and noise. With no simulated QUAD it is the baseline only. Settings are in RAM, a reset
// restores the electrometer defaults (mode 2, continuous, as the real one starts).
//
// Gordon Anderson, December 2026
//
#include "Variants.h"
#include "TestSim.h"

#if defined(TestMode) && SimElectrometer
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "Serial.h"
#include <Arduino.h>

#define EL_IDLE        0
#define EL_ARMED       1
#define EL_ACQUIRING   2
#define EL_CALFACTOR   1977.0       // ADC counts (16 bit) per nA at unit gain
#define EL_PROCESS_US  200          // Burst processing time after the last sample

static int      elMode       = 2;         // 0 idle, 1 triggered, 2 continuous
static int      elRate       = 100000;    // Sample rate, Hz
static int      elNumP       = 100;       // Points in a triggered burst
static int      elGain       = 1;
static int      elAvgN       = 1000;
static float    elFilter     = 10.0;
static float    elBias       = 3.3;
static int      elZero       = 45000;
static bool     elNeg        = true;      // Polarity NEG
static bool     elPA         = false;     // Range pA, else nA
static int      elClip       = 0;
static int      elState      = EL_IDLE;
static uint32_t elCount      = 0;         // Completed bursts, 24 bit
static int      elMissed     = 0;
static bool     elValid      = false;     // A burst has completed since the mode was set
static int32_t  elSum        = 0;         // Last burst sum, 12 bit counts
static int32_t  elPending    = 0;         // Sum of the burst in progress
static int      elADC        = 0;         // Last burst average, 16 bit counts
static int      elPendingADC = 0;
static uint32_t elDoneAt     = 0;         // micros() when the burst in progress completes
static bool     elZeroed     = false;

bool SimElectPresent(uint8_t add) { return add == SIM_ELECT_ADDR; }

// The signal now, 12 bit counts a sample
static float elSignal(void)
{
  float sig = 0;
#if SimQUAD
  sig = SimQUADsignal(SIM_QUAD_BRD);
#endif
  float s = 2.0 + 1600.0 * sig * (float)elGain * (elPA ? 1000.0 : 1.0);
  s += SimNoise(1.0 + 0.01 * s);
  if (s < 0) s = 0;
  if (s > 4095) s = 4095;
  return s;
}

// Completes a burst whose time is up
static void elUpdate(void)
{
  if (elState != EL_ACQUIRING) return;
  if ((int32_t)(micros() - elDoneAt) < 0) return;
  elSum   = elPending;                     // The sum is published before the count moves
  elADC   = elPendingADC;
  elValid = true;
  elCount = (elCount + 1) & 0xFFFFFF;
  elState = (elMode == 1) ? EL_ARMED : EL_IDLE;
}

static bool elTrigger(void)
{
  elUpdate();
  if (elMode != 1) return false;
  if (elState != EL_ARMED)
  {
    elMissed++;
    return false;
  }
  float s      = elSignal();
  elPending    = (int32_t)(s * (float)elNumP);
  elPendingADC = (int)(s * 16.0);
  elDoneAt     = micros() + (uint32_t)((float)elNumP * 1000000.0 / (float)elRate) + EL_PROCESS_US;
  elState      = EL_ACQUIRING;
  return true;
}

static void elSetMode(int mode)
{
  elMode  = mode;
  elState = (mode == 1) ? EL_ARMED : EL_IDLE;
  elValid = false;
}

void SimElectHWtrigger(void) { elTrigger(); }

bool SimElectSend(uint8_t cmd)
{
  switch (cmd)
  {
    case 0x0B: elTrigger(); break;                       // Ignored, and counted as missed, if busy
    case 0x09: elUpdate(); if (elMode == 1 && elState == EL_IDLE) elState = EL_ARMED; break;
    case 0x0A: elZeroed = true; break;
    default: break;                                      // The device ACKs any command byte
  }
  return true;
}

static void put24(uint8_t *b, uint32_t v) { b[0] = v; b[1] = v >> 8; b[2] = v >> 16; }

bool SimElectRead(uint8_t cmd, uint8_t *buf, int n)
{
  int len = 0;

  elUpdate();
  switch (cmd)
  {
    case 0x83: buf[0] = elMode;           len = 1; break;
    case 0x84: buf[0] = elGain;           len = 1; break;
    case 0x85: buf[0] = elNeg ? 1 : 0;    len = 1; break;
    case 0x86: buf[0] = elPA ? 1 : 0;     len = 1; break;
    case 0x89: buf[0] = elState;          len = 1; break;
    case 0x8A: put24(buf, elCount);       len = 3; break;
    case 0x8B:
      if (n != 7) return false;
      put24(buf, elCount);
      buf[3] = elSum; buf[4] = elSum >> 8; buf[5] = elSum >> 16; buf[6] = elSum >> 24;
      len = 7;
      break;
    case 0x8C: buf[0] = elZero; buf[1] = elZero >> 8; len = 2; break;
    case 0xA1:
      {
        int a = (elMode == 1) ? elADC : (int)(elSignal() * 16.0);
        buf[0] = a; buf[1] = a >> 8; len = 2;
      }
      break;
    case 0xA2:
      {
        float c = ((elMode == 1) ? elADC : elSignal() * 16.0) / (EL_CALFACTOR * elGain);
        memcpy(buf, &c, 4); len = 4;
      }
      break;
    default: return false;                               // Nothing queued, a short read
  }
  return (len == n);
}

// ASCII command lines, TWI_CMD
static void ack(void)               { serial->println("\x06"); }
static void nak(void)               { serial->println("\x15?"); }
static void ackv(int v)             { serial->print("\x06"); serial->println(v); }
static void ackf(float v)           { serial->print("\x06"); serial->println(v); }
static void acks(const char *v)     { serial->print("\x06"); serial->println(v); }

// Parses an integer argument in [lo, hi]
static bool intArg(const char *a, int lo, int hi, int *v)
{
  char *end;
  if (a == NULL) return false;
  long l = strtol(a, &end, 10);
  if ((end == a) || (l < lo) || (l > hi)) return false;
  *v = (int)l;
  return true;
}

static bool floatArg(const char *a, float lo, float hi, float *v)
{
  char *end;
  if (a == NULL) return false;
  float f = strtod(a, &end);
  if ((end == a) || !(f >= lo) || !(f <= hi)) return false;
  *v = f;
  return true;
}

void SimElectLine(const char *line)
{
  char  buf[34];
  char *cmd, *arg;
  int   iv;
  float fv;

  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = 0;
  cmd = strtok(buf, " ,\r\n");
  arg = strtok(NULL, " ,\r\n");
  if (cmd == NULL) { nak(); return; }
  for (char *p = cmd; *p; p++) *p = toupper(*p);
  elUpdate();
  if      (!strcmp(cmd, "GVER"))     acks("IsoElectrometer, version 1.2 Oct 31, 2026, simulated");
  else if (!strcmp(cmd, "?NAME"))    acks("IsoElectrometer");
  else if (!strcmp(cmd, "SMODE"))    { if (intArg(arg, 0, 2, &iv)) { elSetMode(iv); ack(); } else nak(); }
  else if (!strcmp(cmd, "GMODE"))    ackv(elMode);
  else if (!strcmp(cmd, "CONFIG"))   { elSetMode(elMode); ack(); }
  else if (!strcmp(cmd, "STRIG"))    { if (elTrigger()) ack(); else nak(); }
  else if (!strcmp(cmd, "GTRIGST"))  { const char *n[] = {"IDLE", "ARMED", "ACQUIRING", "PROCESSING"}; acks(n[elState & 3]); }
  else if (!strcmp(cmd, "GTRIGCNT")) ackv(elCount);
  else if (!strcmp(cmd, "GTRIGMIS")) ackv(elMissed);
  else if (!strcmp(cmd, "GCFGERR"))  ackv(0);
  else if (!strcmp(cmd, "RSUM"))     ackv(elValid ? elSum : 0);
  else if (!strcmp(cmd, "RADC") || !strcmp(cmd, "RCUR"))
  {
    if ((elMode == 1) && !elValid) { nak(); return; }
    int a = (elMode == 1) ? elADC : (int)(elSignal() * 16.0);
    if (cmd[1] == 'A') ackv(a);
    else ackf((float)a / (EL_CALFACTOR * elGain));
  }
  else if (!strcmp(cmd, "SSRATE"))   { if (intArg(arg, 100, 100000, &iv)) { elRate = iv; ack(); } else nak(); }
  else if (!strcmp(cmd, "GSRATE") || !strcmp(cmd, "GSRATEA")) ackv(elRate);
  else if (!strcmp(cmd, "SANUMS"))   { if (intArg(arg, 10, 3000, &iv)) { elAvgN = iv; ack(); } else nak(); }
  else if (!strcmp(cmd, "GANUMS"))   ackv(elAvgN);
  else if (!strcmp(cmd, "SNUMP"))    { if (intArg(arg, 10, 5000, &iv)) { elNumP = iv; ack(); } else nak(); }
  else if (!strcmp(cmd, "GNUMP"))    ackv(elNumP);
  else if (!strcmp(cmd, "SFILTER"))  { if (floatArg(arg, 1, 10000, &fv)) { elFilter = fv; ack(); } else nak(); }
  else if (!strcmp(cmd, "GFILTER"))  ackf(elFilter);
  else if (!strcmp(cmd, "SBIAS"))    { if (floatArg(arg, 0, 3.3, &fv)) { elBias = fv; ack(); } else nak(); }
  else if (!strcmp(cmd, "GBIAS"))    ackf(elBias);
  else if (!strcmp(cmd, "SGAIN"))
  {
    if (intArg(arg, 1, 32, &iv) && ((iv & (iv - 1)) == 0)) { elGain = iv; ack(); } else nak();
  }
  else if (!strcmp(cmd, "GGAIN"))    ackv(elGain);
  else if (!strcmp(cmd, "ZERO"))     { elZeroed = true; ack(); }
  else if (!strcmp(cmd, "GZEROST"))  acks(elZeroed ? "OK" : "NEVER");
  else if (!strcmp(cmd, "SZERO"))    { if (intArg(arg, 0, 65535, &iv)) { elZero = iv; ack(); } else nak(); }
  else if (!strcmp(cmd, "GZERO"))    ackv(elZero);
  else if (!strcmp(cmd, "SPOL"))
  {
    if (arg && !strcasecmp(arg, "POS")) { elNeg = false; ack(); }
    else if (arg && !strcasecmp(arg, "NEG")) { elNeg = true; ack(); }
    else nak();
  }
  else if (!strcmp(cmd, "GPOL"))     acks(elNeg ? "NEG" : "POS");
  else if (!strcmp(cmd, "SRNG"))
  {
    if (arg && !strcasecmp(arg, "nA")) { elPA = false; ack(); }
    else if (arg && !strcasecmp(arg, "pA")) { elPA = true; ack(); }
    else nak();
  }
  else if (!strcmp(cmd, "GRNG"))     acks(elPA ? "pA" : "nA");
  else if (!strcmp(cmd, "SCLIP"))    { if (intArg(arg, 0, 1, &iv)) { elClip = iv; ack(); } else nak(); }
  else if (!strcmp(cmd, "GCLIP"))    ackv(elClip);
  else if (!strcmp(cmd, "?CALF"))    ackf(EL_CALFACTOR);
  else if (!strcmp(cmd, "GTWIADD"))  acks("20");
  else if (!strcmp(cmd, "SAVE") || !strcmp(cmd, "RESTORE")) ack();
  else nak();
}

void SimElectReport(void)
{
  elUpdate();
  serial->print("TWI1,0x"); serial->print(SIM_ELECT_ADDR, HEX);
  serial->print(",IsolatedElectrometer, mode "); serial->print(elMode);
  serial->print(", bursts "); serial->print(elCount);
  serial->print(", missed "); serial->println(elMissed);
}

#endif
