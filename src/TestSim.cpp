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
#define SIM_QUAD_BRD  1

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
