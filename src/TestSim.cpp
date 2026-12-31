// TestSim: simulated modules for TestMode builds
//
// A TestMode build runs on a bare Arduino Due with no MIPS modules. To let the host software be
// tested against real module command sets, this file simulates the module EEPROMs: at power up
// ScanHardware() reads each board and address, and a simulated module answers with its default
// settings structure (from Variants.cpp), so the normal init code finds and sets up the module.
// Writes (module SAVE) go to a RAM copy, so save and restore can be tested until the next reset.
//
// The chip level DAC and ADC functions in Hardware.cpp return at once in TestMode, and each
// module's readback code (DCbias.cpp, ESI.cpp, RFdriver.cpp) replaces the ADC values with
// simulated readbacks, see the TestMode blocks there.
//
// Simulated set, selected with build flags (see TestSim.h and env:dueTest in platformio.ini):
//   Board A, 0x50  RF driver, 2 channels (model 1)      SimRFdriver, default on
//   Board A, 0x52  DC bias, channels 1-8                SimDCbias >= 1, default 2
//   Board A, 0x54  ESI, 2 channels                      SimESI, default on
//   Board B, 0x50  RF QUAD, Rev 1 or Rev 3              SimQUAD = 1 or 3, default off
//   Board B, 0x52  DC bias, channels 9-16               SimDCbias = 2
//   TWI1,    0x20  IsolatedElectrometer                 SimElectrometer, default off (TestSimElect.cpp)
//
// Gordon Anderson, November 2026
//
#include "Variants.h"
#include "TestSim.h"

#ifdef TestMode
#include <string.h>
#include <math.h>
#include "Hardware.h"
#include "Serial.h"
#include "Errors.h"
#include "DIO.h"
#include "QUADscan.h"
#include <Arduino.h>

#define SIM_EEPROM_SIZE 512

typedef struct
{
  int8_t      brd;          // Board select, 0 = A, 1 = B
  uint8_t     addr;         // EEPROM TWI address
  const char *name;         // For the TSIM report
  const void *defaults;     // Default settings structure
  uint16_t    size;         // Size of the defaults
  uint8_t    *image;        // RAM copy of the EEPROM, allocated on first use
} SimModule;

#if SimQUAD
// The QUAD EEPROM defaults, Rev 1 or Rev 3, built from RFA_Rev1 by simQUADfill before first use
static RFAdata simQUAD;
static int     simQUADrev = SimQUAD;
#endif

static SimModule simModules[] = {
#if SimRFdriver
  {0, 0x50, "RF driver",          &RFDD_A_Rev_1,   sizeof(RFdriverData), NULL},
#endif
#if SimDCbias >= 1
  {0, 0x52, "DC bias, ch 1-8",    &DCbD_250_Rev_1, sizeof(DCbiasData),   NULL},
#endif
#if SimESI
  {0, 0x54, "ESI",                &ESI_Rev_1,      sizeof(ESIdata),      NULL},
#endif
#if SimQUAD
  {1, 0x50, "RF QUAD",            &simQUAD,        sizeof(RFAdata),      NULL},
#endif
#if SimDCbias >= 2
  {1, 0x52, "DC bias, ch 9-16",   &DCbD_250_Rev_1, sizeof(DCbiasData),   NULL},
#endif
  {-1, 0, NULL, NULL, 0, NULL}    // End marker, keeps the table valid with every module off
};
#define NUM_SIM_MODULES (sizeof(simModules) / sizeof(simModules[0]) - 1)

#if SimQUAD
// Fills simQUAD with the defaults for a Rev 1 or Rev 3 module. Rev 3 takes the same settings
// SRFAREV3 (setRFArev3 in RFamp.cpp) makes, keep the two in step. Rev 1 resolving DC goes through
// DC bias channels 9 and 10 when the board B DC bias module is simulated, so QSCAN works out of the box.
static void simQUADfill(int rev)
{
  simQUAD = RFA_Rev1;
#if SimDCbias >= 2
  simQUAD.DCBchan = 9;
#endif
  if(rev != 3) return;
  simQUAD.Rev = 3;
  simQUAD.DACchans[0].m = 2600;
  simQUAD.DACchans[0].b = 0;
  simQUAD.DACchans[1].m = 13.88;
  simQUAD.DACchans[1].b = 0;
  simQUAD.DACchansLR.m = 13.88;
  simQUAD.DACchansLR.b = 0;
  simQUAD.rbBoard = SIM_QUAD_BRD;
  simQUAD.rbADDR = 0x20;
  simQUAD.DACresDCCtrl[0].m = simQUAD.DACresDCCtrl[1].m = -219;
  simQUAD.DACresDCCtrl[0].b = simQUAD.DACresDCCtrl[1].b = 132016;
  simQUAD.ADCresDCCtrl[0].m = simQUAD.ADCresDCCtrl[1].m = 50;
  simQUAD.ADCresDCCtrl[0].b = simQUAD.ADCresDCCtrl[1].b = 32000;
  simQUAD.ADCresDCCtrl[DCmonHVP].m = 100;
  simQUAD.ADCresDCCtrl[DCmonHVP].b = 0;
  simQUAD.ADCresDCCtrl[DCmonHVN].m = -100;
  simQUAD.ADCresDCCtrl[DCmonHVN].b = 65535;
  for(int i = 0; i < 4; i++) simQUAD.ADCresDCCtrl[i].Chan = i;
}
#endif

// Finds the simulated module at the selected board and the EEPROM address. The upper address
// bit of a 512 byte EEPROM is carried in the TWI address LSB, so it is masked off here.
static SimModule *findSim(uint16_t dadr)
{
  int brd = SelectedBoard();
  for (unsigned i = 0; i < NUM_SIM_MODULES; i++)
  {
    if ((simModules[i].brd == brd) && (simModules[i].addr == (dadr & 0xFE)))
    {
      if (simModules[i].image == NULL)
      {
        uint16_t n = simModules[i].size > SIM_EEPROM_SIZE ? simModules[i].size : SIM_EEPROM_SIZE;
        simModules[i].image = new uint8_t[n];
        if (simModules[i].image == NULL) return NULL;
        memset(simModules[i].image, 0xFF, n);
#if SimQUAD
        if(simModules[i].defaults == &simQUAD) simQUADfill(simQUADrev);
#endif
        memcpy(simModules[i].image, simModules[i].defaults, simModules[i].size);
      }
      return &simModules[i];
    }
  }
  return NULL;
}

static uint16_t imageSize(SimModule *m)
{
  return m->size > SIM_EEPROM_SIZE ? m->size : SIM_EEPROM_SIZE;
}

int SimReadEEPROM(void *dst, uint16_t dadr, uint16_t address, uint16_t count)
{
  SimModule *m = findSim(dadr);
  if (m == NULL) return 2;
  if ((uint32_t)address + count > imageSize(m)) return -1;
  memcpy(dst, &m->image[address], count);
  return 0;
}

int SimWriteEEPROM(const void *src, uint16_t dadr, uint16_t address, uint16_t count)
{
  SimModule *m = findSim(dadr);
  if (m == NULL) return 2;
  if ((uint32_t)address + count > imageSize(m)) return -1;
  memcpy(&m->image[address], src, count);
  return 0;
}

// RF model: a head that resonates at SIM_RF_F0 with half power bandwidth SIM_RF_BW. At resonance
// the level is SIM_RF_GAIN Vp-p per percent of drive, so the default 50% maximum drive gives
// about 600 Vp-p. Power rises with the square of drive, 10 W at 50%.
#define SIM_RF_F0     1100000.0
#define SIM_RF_BW     80000.0
#define SIM_RF_GAIN   12.0

float SimRFlevel(float drive, int freq)
{
  if (drive <= 0) return 0;
  float x = ((float)freq - SIM_RF_F0) / (SIM_RF_BW / 2.0);
  return drive * SIM_RF_GAIN / sqrt(1.0 + x * x);
}

float SimRFpower(float drive)
{
  if (drive <= 0) return 0;
  return drive * drive / 250.0;
}

// RF QUAD model: a tank that resonates at SIM_QUAD_F0, the default frequency of a new module, with
// half power bandwidth SIM_QUAD_BW, wide enough for the auto tune coarse step (20 kHz) to see.
// At resonance the level is SIM_QUAD_GAIN Vp-p per percent of drive, so the 4000 Vp-p full scale
// needs 80% drive, and auto tune's 10% drive gives 500 Vp-p.
#define SIM_QUAD_F0    1000000.0
#define SIM_QUAD_BW    60000.0
#define SIM_QUAD_GAIN  50.0

float SimQUADlevel(float drive, int freq)
{
  if (drive <= 0) return 0;
  float x = ((float)freq - SIM_QUAD_F0) / (SIM_QUAD_BW / 2.0);
  return drive * SIM_QUAD_GAIN / sqrt(1.0 + x * x);
}

// SWR 1.1 at resonance, rising off resonance, limited to 100 as RFA_loop does
float SimQUADswr(int freq)
{
  float x = fabs(((float)freq - SIM_QUAD_F0) / (SIM_QUAD_BW / 2.0));
  float swr = 1.1 + 2.0 * x;
  return swr > 100 ? 100 : swr;
}

#if SimQUAD
// Synthetic spectrum. Two line sets, selected with STSIMSPEC:
//   PFTBA (perfluorotributylamine), the usual quadrupole tuning compound, approximate electron
//   impact relative intensities. Exact masses, so the peaks show the fluorine mass defect (614 at
//   613.965), as on a real system.
//   AIR, the usual air and water background of a vacuum system.
// m1 is the M+1 isotope fraction (1.1% per carbon, 0.37% per nitrogen); M+2 is taken as m1^2/2.
typedef struct { float mz; float intensity; float m1; } SimPeak;
static const SimPeak simPFTBA[] = {
  { 30.998, 0.015, 0.011},   // CF
  { 49.997, 0.015, 0.011},   // CF2
  { 68.995, 1.000, 0.011},   // CF3
  { 99.994, 0.120, 0.022},   // C2F4
  {118.992, 0.060, 0.022},   // C2F5
  {130.992, 0.450, 0.033},   // C3F5
  {149.990, 0.030, 0.033},   // C3F6
  {168.989, 0.040, 0.033},   // C3F7
  {180.989, 0.020, 0.044},   // C4F7
  {218.986, 0.500, 0.044},   // C4F9
  {263.987, 0.100, 0.059},   // C5F10N
  {413.977, 0.030, 0.092},   // C8F16N
  {463.974, 0.015, 0.103},   // C9F18N
  {501.971, 0.080, 0.103},   // C9F20N
  {575.968, 0.010, 0.125},   // C11F22N
  {613.965, 0.020, 0.136},   // C12F24N
};
static const SimPeak simAIR[] = {
  { 14.003, 0.010, 0.004},   // N
  { 15.995, 0.010, 0.000},   // O
  { 17.003, 0.030, 0.000},   // OH
  { 18.011, 0.120, 0.000},   // H2O
  { 28.006, 0.200, 0.007},   // N2
  { 31.990, 0.050, 0.001},   // O2
  { 39.962, 0.004, 0.000},   // Ar
  { 43.990, 0.008, 0.011},   // CO2
};
#define SIM_NUM_PFTBA  (sizeof(simPFTBA) / sizeof(simPFTBA[0]))
#define SIM_NUM_AIR    (sizeof(simAIR) / sizeof(simAIR[0]))
#define SIM_ISO_STEP   1.00336    // 13C - 12C

int   SimSpectrum = SIM_SPEC_PFTBA | SIM_SPEC_AIR;   // STSIMSPEC
float SimSigGain  = 1.0;                             // STSIMSIG

// The simulated quad is 0.1% larger than its Ro setting, so the peaks appear 0.2% high in
// commanded m/z (614 at about 615.2) and the mass calibration table has something to correct.
#define SIM_QUAD_RO_ERROR  1.001
#define SIM_APEX_A         0.16784    // U/V0-p at the stability diagram apex
#define SIM_RFONLY_CUTOFF  (0.706 / 0.908)  // RF only, the low mass cutoff as a fraction of m

// Transmission falls slowly with mass, 1 at m/z 69, about 0.5 at 614
static float simMassTrans(float m) { return (1.0 + 69.0 / 500.0) / (1.0 + m / 500.0); }

// Chemical background, a baseline that falls off with mass (about 10 counts at m/z 69, gain 1)
static float simBackground(float m) { return 0.003 * exp(-m / 150.0); }

// The response at set mass m to a line at mass mz, base width w amu. A flat top of half width h
// with error function edges of width s (the stability edges plus ion energy spread), and a small
// exponential tail on the low mass side of the peak. Near the apex h becomes small next to s, the
// peak becomes triangular and its height falls, as on a real quad.
static float simPeakShape(float dm, float w)
{
  float h = 0.30 * w;
  float s = 0.12 * w + 0.03;
  float shape = 0;
  if (fabs(dm) < h + 4.0 * s) shape = 0.5 * (erff((dm + h) / s) - erff((dm - h) / s));
  // dm = line mass - set mass, the tail is where the set mass is below the line
  if (dm > h) shape += 0.02 * erff(h / s) * exp(-(dm - h) / (0.4 * w + 0.2));
  return shape;
}

// Adds a line set at set mass m
static float simLines(const SimPeak *p, unsigned n, float m, float w, float t)
{
  float sig = 0;
  float reach = 0.30 * w + 4.0 * (0.12 * w + 0.03) + 3.0 * (0.4 * w + 0.2);
  for (unsigned i = 0; i < n; i++)
  {
    float iso[3] = { 1.0, p[i].m1, p[i].m1 * p[i].m1 / 2.0f };
    for (int k = 0; k < 3; k++)
    {
      if (iso[k] <= 0) continue;
      float dm = p[i].mz + k * SIM_ISO_STEP - m;
      if ((dm < -reach) || (dm > reach)) continue;
      sig += p[i].intensity * iso[k] * t * simPeakShape(dm, w);
    }
  }
  return sig;
}

// RF only, a high pass filter: every line above the low mass cutoff
static float simRFonly(const SimPeak *p, unsigned n, float m)
{
  float sig = 0;
  for (unsigned i = 0; i < n; i++) for (int k = 0; k < 3; k++)
  {
    float in = k == 0 ? 1.0 : (k == 1 ? p[i].m1 : p[i].m1 * p[i].m1 / 2.0);
    float mz = p[i].mz + k * SIM_ISO_STEP;
    if (mz > m * SIM_RFONLY_CUTOFF) sig += p[i].intensity * in * simMassTrans(mz);
  }
  return sig;
}

// The relative ion signal for module b at its present settings, m/z 69 is about 1 at gain 1.
// Uses what the firmware actually commands, so the calibration table, the resolution scaling,
// SRDCENA and the DC supply all change the spectrum as they would on a real system:
//   - the mass at the apex follows the real RF level (closed loop: the setpoint up to what 100%
//     drive gives at this frequency; open loop: the drive), through the inverse of QUADupdate
//   - the peak width follows U/V: width = m (0.16784 - U/V0-p) / 0.126 (Dawson, see QUADscan.h)
//   - no DC (SRDCENA FALSE, supply off, Rev 1 with no DC bias channel): RF only, every ion above
//     the low mass cutoff passes
// Times STSIMSIG. A module that is off, or has no RF, gives 0.
float SimQUADsignal(int b)
{
  RFAdata *q = RFAarray[b];
  if ((q == NULL) || !q->Enabled) return 0;
  float maxv = SimQUADlevel(100.0, q->Freq);
  float vpp  = q->Mode ? SimQUADlevel(q->Drive, q->Freq) : fmin(q->SetPoint, maxv);
  if (vpp <= 1.0) return 0;
  float ro = q->Ro * SIM_QUAD_RO_ERROR / 1000.0;
  float m  = vpp / (2.0 * 0.000000072226 * (float)q->Freq * (float)q->Freq * ro * ro);
  // Resolving DC on the poles
  float u = q->ResolvingDC;
  bool  dcOn = ResolvingDCenable && (digitalRead(PWR_ON) == LOW) && RFAresolvingDCReady(b);
  if (!dcOn) u = 0;
  u = fabs(u);
  if (u > (q->Rev == 3 ? 600.0 : 250.0)) u = (q->Rev == 3 ? 600.0 : 250.0);   // Supply limits
  float a = u / (vpp / 2.0);
  float sig = 0;
  bool  bg = (SimSpectrum & (SIM_SPEC_PFTBA | SIM_SPEC_AIR)) != 0;
  if (a < 0.001)
  {
    if (SimSpectrum & SIM_SPEC_PFTBA) sig += simRFonly(simPFTBA, SIM_NUM_PFTBA, m);
    if (SimSpectrum & SIM_SPEC_AIR)   sig += simRFonly(simAIR, SIM_NUM_AIR, m);
    // Background above the cutoff, the integral of simBackground over a peak width of about 1.7 amu
    if (bg) sig += 0.26 * exp(-m * SIM_RFONLY_CUTOFF / 150.0);
    return sig * SimSigGain;
  }
  float w = m * (SIM_APEX_A - a) / QUADresWIDTH;   // Base width, amu
  if (w <= 0.02) return 0;                        // Past the apex, nothing is stable
  float t = simMassTrans(m) * w / (w + 0.5);      // Transmission, falls with mass and as the peak narrows
  if (SimSpectrum & SIM_SPEC_PFTBA) sig += simLines(simPFTBA, SIM_NUM_PFTBA, m, w, t);
  if (SimSpectrum & SIM_SPEC_AIR)   sig += simLines(simAIR, SIM_NUM_AIR, m, w, t);
  if (bg) sig += simBackground(m) * t;
  return sig * SimSigGain;
}

// The ADC sum for the synthetic spectrum: about 3000 counts a sample for m/z 69 at 1 amu
// resolution, a 20 count electronic baseline, limited to the 12 bit range. Noise, times
// SimNoiseScale: 2 counts electronic, ion statistics that grow with the square root of the
// signal, and 0.5% source fluctuation.
int SimQUADadcSum(int b, int samples)
{
  float ion = 4500.0 * SimQUADsignal(b);
  float s = 20.0 + ion;
  s += SimNoise(2.0 + 0.5 * sqrt(ion) + 0.005 * ion);
  if (s < 0) s = 0;
  if (s > 4095) s = 4095;
  return (int)(s * (float)samples);
}

// STSIMSPEC,PFTBA|AIR|BOTH|NONE selects the simulated spectrum
void SetSimSpectrum(char *spec)
{
  String token = spec;
  if (token == "PFTBA") SimSpectrum = SIM_SPEC_PFTBA;
  else if (token == "AIR") SimSpectrum = SIM_SPEC_AIR;
  else if (token == "BOTH") SimSpectrum = SIM_SPEC_PFTBA | SIM_SPEC_AIR;
  else if (token == "NONE") SimSpectrum = 0;
  else BADARG;
  SendACK;
}

static const char *simSpecName(void)
{
  switch (SimSpectrum)
  {
    case SIM_SPEC_PFTBA: return "PFTBA";
    case SIM_SPEC_AIR: return "AIR";
    case SIM_SPEC_PFTBA | SIM_SPEC_AIR: return "BOTH";
    default: return "NONE";
  }
}

void GetSimSpectrum(void)
{
  SendACKonly;
  if (!SerialMute) serial->println(simSpecName());
}

// STSIMSIG,gain sets the signal gain, 0 to 100, 1 is the default
void SetSimSigGain(char *gain)
{
  String token = gain;
  float g = token.toFloat();
  if ((g < 0) || (g > 100)) BADARG;
  SimSigGain = g;
  SendACK;
}

void GetSimSigGain(void)
{
  SendACKonly;
  if (!SerialMute) serial->println(SimSigGain, 3);
}

// Swaps the simulated QUAD for a module of the other revision, as if the board was changed and
// the system was restarted: the EEPROM settings (not the mass calibration record) and the live
// settings go back to the defaults for that revision. Save with SAVEM,RFA to keep it until reset.
void SetSimQUADrev(int rev)
{
  SimModule *m = NULL;

  for (unsigned i = 0; i < NUM_SIM_MODULES; i++) if (simModules[i].defaults == &simQUAD) m = &simModules[i];
  if ((m == NULL) || ((rev != 1) && (rev != 3))) BADARG;
  simQUADrev = rev;
  simQUADfill(rev);
  if (m->image != NULL) memcpy(m->image, &simQUAD, sizeof(RFAdata));
  if (RFAarray[m->brd] != NULL)
  {
    uint8_t ea = RFAarray[m->brd]->EEPROMadr;
    *RFAarray[m->brd] = simQUAD;
    RFAarray[m->brd]->EEPROMadr = ea;
    RFAupdate = true;
  }
  SendACK;
}

void GetSimQUADrev(void)
{
  SendACKonly;
  if (SerialMute) return;
  // The live revision, SRFAREV3 can also change it
  if (RFAarray[SIM_QUAD_BRD] != NULL) serial->println(RFAarray[SIM_QUAD_BRD]->Rev);
  else serial->println(0);
}
#else
void SetSimQUADrev(int rev) { BADARG; }
void SetSimSpectrum(char *spec) { BADARG; }
void GetSimSpectrum(void) { BADARG; }
void SetSimSigGain(char *gain) { BADARG; }
void GetSimSigGain(void) { BADARG; }

void GetSimQUADrev(void)
{
  SendACKonly;
  if (!SerialMute) serial->println(0);
}
#endif

float SimNoiseScale = 1.0;

float SimNoise(float amplitude)
{
  static bool seeded = false;
  if (!seeded)
  {
    randomSeed(analogRead(A0) ^ micros());   // A0 is unconnected on a bare Due
    seeded = true;
  }
  if (SimNoiseScale <= 0) return 0;
  return amplitude * SimNoiseScale * ((float)random(-10000, 10001) / 10000.0);
}

// Simulated digital input. One input at a time carries a square wave of SimDIfreq Hz. The edges follow a
// fixed schedule (no drift), each shifted at random by up to +/- SimDIjitter mS times SimNoiseScale, and they
// are made from the main loop, so the DIC report also carries the real main loop latency, as on hardware.
#define SIM_DI_MAXFREQ  500.0

static int      simDIch    = -1;       // 0 = Q ... 7 = X, -1 = off
static float    simDIfreq  = 0;        // Hz
static int      simDIlevel = 0;
static uint32_t simDIhalf  = 0;        // Half period, uS
static uint32_t simDIbase  = 0;        // Nominal time of the next edge, uS
static uint32_t simDInext  = 0;        // Next edge time with jitter, uS
float           SimDIjitter = 1.0;     // mS, STSIMDIJIT

static uint32_t simDIedgeTime(uint32_t base)
{
  float j = SimDIjitter * 1000.0;
  if (j > 0.45 * simDIhalf) j = 0.45 * simDIhalf;   // Keep the edges in order
  return base + (int32_t)SimNoise(j);
}

void SimDItask(void)
{
  if (simDIch < 0) return;
  uint32_t now = micros();
  if ((int32_t)(now - simDInext) < 0) return;
  simDIlevel ^= 1;
  DIOsimEdge(simDIch, simDIlevel);
  simDIbase += simDIhalf;
  // If the main loop was held up for more than a half period, restart the schedule from now
  if ((int32_t)(now - simDIbase) > 0) simDIbase = now + simDIhalf;
  simDInext = simDIedgeTime(simDIbase);
}

bool SimDIactive(int i) { return (simDIch >= 0) && (i == simDIch); }

int  SimDIlevel(int i)  { return SimDIactive(i) ? simDIlevel : 0; }

// Starts (hz > 0) or stops (hz = 0) the simulated input ch, 0 = Q ... 7 = X. False if hz is out of range.
static bool simDIstart(int ch, float hz)
{
  if (hz == 0)
  {
    simDIch = -1;
    simDIfreq = 0;
    return true;
  }
  if ((ch < 0) || (ch > 7) || (hz < 0.01) || (hz > SIM_DI_MAXFREQ)) return false;
  simDIch    = ch;
  simDIfreq  = hz;
  simDIhalf  = (uint32_t)(500000.0 / hz);
  simDIlevel = 0;
  simDIbase  = micros() + simDIhalf;
  simDInext  = simDIedgeTime(simDIbase);
  return true;
}

void SetSimDI(char *input, char *freq)
{
  String f = freq;
  float  hz = f.toFloat();

  if (strcmp(input, "NA") == 0) hz = 0;
  else if ((input[0] < 'Q') || (input[0] > 'X') || (input[1] != 0)) BADARG;
  if (!simDIstart(input[0] - 'Q', hz)) BADARG;
  SendACK;
}

// SRPTF,Hz: simulates the input most recently enabled with RPT at Hz, 0 stops. NAKs if no RPT is active.
void SetSimRPTfreq(char *freq)
{
  String f = freq;
  float  hz = f.toFloat();

  if (hz == 0)
  {
    simDIstart(-1, 0);
    SendACK;
    return;
  }
  if (SimRPTinput < 0) BADARG;
  if (!simDIstart(SimRPTinput, hz)) BADARG;
  SendACK;
}

// GRPTF: the simulated frequency of the RPT input, 0 if it is not being simulated
void GetSimRPTfreq(void)
{
  SendACKonly;
  if (SerialMute) return;
  serial->println(((SimRPTinput >= 0) && (simDIch == SimRPTinput)) ? simDIfreq : 0.0);
}

void GetSimDI(void)
{
  SendACKonly;
  if (SerialMute) return;
  serial->print(simDIch < 0 ? "NA" : String((char)('Q' + simDIch)));
  serial->print(",");
  serial->print(simDIfreq);
  serial->print(",");
  serial->println(SimDIjitter);
}

void ReportSimModules(void)
{
  SendACKonly;
  if (SerialMute) return;
  serial->println("TestMode simulated modules, board,address,module");
  for (unsigned i = 0; i < NUM_SIM_MODULES; i++)
  {
    serial->print(simModules[i].brd == 0 ? "A," : "B,");
    serial->print("0x"); serial->print(simModules[i].addr, HEX); serial->print(",");
    serial->print(simModules[i].name);
#if SimQUAD
    if (simModules[i].defaults == &simQUAD)
    {
      serial->print(", Rev ");
      serial->print(RFAarray[SIM_QUAD_BRD] != NULL ? RFAarray[SIM_QUAD_BRD]->Rev : simQUADrev);
      serial->print(" (STSIMQREV)");
    }
#endif
    serial->println("");
  }
  if (NUM_SIM_MODULES == 0) serial->println("none");
#if SimQUAD
  serial->print("QUAD spectrum (STSIMSPEC, STSIMSIG): "); serial->print(simSpecName());
  serial->print(", gain "); serial->println(SimSigGain, 3);
#endif
#if SimElectrometer
  SimElectReport();
#endif
  serial->print("MIPS name (SNAME): "); serial->println(MIPSconfigData.Name);
  serial->print("Readback noise scale (STSIMNOISE): "); serial->println(SimNoiseScale);
  serial->print("Simulated input (STSIMDI, STSIMDIJIT): ");
  if (simDIch < 0) serial->println("none");
  else
  {
    serial->print((char)('Q' + simDIch)); serial->print(", "); serial->print(simDIfreq);
    serial->print(" Hz, jitter +/- "); serial->print(SimDIjitter); serial->println(" mS");
  }
}

#endif
