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
// Simulated set, fixed for now (see MIPS_TESTMODE_PLAN.md for a selectable set):
//   Board A, 0x50  RF driver, 2 channels (model 1)
//   Board A, 0x52  DC bias, channels 1-8
//   Board A, 0x54  ESI, 2 channels
//   Board B, 0x52  DC bias, channels 9-16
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

static SimModule simModules[] = {
  {0, 0x50, "RF driver",          &RFDD_A_Rev_1,   sizeof(RFdriverData), NULL},
  {0, 0x52, "DC bias, ch 1-8",    &DCbD_250_Rev_1, sizeof(DCbiasData),   NULL},
  {0, 0x54, "ESI",                &ESI_Rev_1,      sizeof(ESIdata),      NULL},
  {1, 0x52, "DC bias, ch 9-16",   &DCbD_250_Rev_1, sizeof(DCbiasData),   NULL},
};
#define NUM_SIM_MODULES (sizeof(simModules) / sizeof(simModules[0]))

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
    serial->println(simModules[i].name);
  }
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
