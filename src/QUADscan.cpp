//
// QUADscan
//
// Firmware resident m/z scan support for the RF QUAD module, and the mass calibration
// table the scan applies. Works on any module revision; see the note in QUADscan.h.
//
// Phase 2 implements the calibration table: structure, interpolation, host commands, and
// persistence in a separate EEPROM region. The scan engine itself follows in Phase 3.
//
// Gordon Anderson
//
#include "QUADscan.h"
#include "Variants.h"
#include "Hardware.h"
#include "Serial.h"
#include "Errors.h"
#include "ADCdrv.h"
#include "TWIext.h"
#include "DCbias.h"
#include "RFAmzInput.h"
#include "TestSim.h"
#include <stddef.h>

// Number of bytes the CRC covers: everything up to but NOT including the CRC field.
//
// This must be offsetof(), not sizeof(record) - sizeof(CRC). QUADcalRecord has two bytes of
// trailing padding after CRC, so the subtraction gives 134 rather than 132 and includes the
// CRC field's own bytes in the checksum. At save time memset has zeroed them, so the CRC is
// computed over zeros; on read back those bytes hold the stored CRC, the recomputed value
// differs, and verification fails every single time.
#define QUADcalCRCLEN  offsetof(QUADcalRecord, CRC)
#define QUADcalCRCLENV1 offsetof(QUADcalRecordV1, CRC)

// Defined later in the scan engine section, used before their definitions
// Electrometer acquisition source state, see the Electrometer section in the scan engine
static int  electLast[2]         = {0,0};       // Last completed burst count seen
static bool electHostReady[2]    = {false,false};// Host driven scan initialised by SQSEINIT
static bool electHostPending[2]  = {false,false};// Host driven scan has a triggered point not yet read

static void QUADscanParmsInit(int brd);
static int  QUADscanPointCount(int b);

// Allocated at init time for any board that has an RF QUAD module present. A NULL entry
// means no module is present on that board, so the calibration table costs 8 bytes of BSS
// rather than 248 on a system that does not use it. This follows the same pattern as
// RFAarray/RFAstates in RFamp.cpp.
QUADcal *QUADcalTable[2] = {NULL,NULL};

// Compile time guards. The failure mode this prevents is a calibration that quietly stops
// surviving power cycles, which would otherwise be diagnosed as flaky hardware.
static_assert(sizeof(RFAdata) <= QUADcalEEPROMOFFSET,
              "RFAdata has grown into the QUAD cal table EEPROM region");
static_assert(QUADcalEEPROMOFFSET + sizeof(QUADcalRecord) <= QUADcalEEPROMSIZE,
              "QUAD cal record does not fit in the module EEPROM");
// WriteEEPROM writes fixed 16 byte chunks from the supplied address, and an AT24C04 page
// write wraps within its 16 byte page. An unaligned offset therefore corrupts the record
// while still reporting success.
static_assert((QUADcalEEPROMOFFSET % 16) == 0,
              "QUAD cal EEPROM offset must be 16 byte page aligned, see QUADscan.h");

// CRC16, CCITT polynomial. Used only to tell a valid record from an uninitialised or
// corrupt EEPROM region, so the specific polynomial does not matter as long as it is
// stable across firmware versions.
static uint16_t QUADcalCRC(const uint8_t *data, int len)
{
  uint16_t crc = 0xFFFF;

  for(int i = 0; i < len; i++)
  {
    crc ^= (uint16_t)data[i] << 8;
    for(int b = 0; b < 8; b++)
    {
      if(crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else crc <<= 1;
    }
  }
  return crc;
}

// Clear a board's table to the defaults: no points, disabled. The resolution scale is kept
// unless resetScale is set (init only): the host pushes the table with SQCNUM 0 before every
// scan, and the scale describes the quad and drive, not the table.
static void QUADcalClear(int b, bool resetScale)
{
  float sf = QUADcalTable[b]->ResScale;

  memset(QUADcalTable[b], 0, sizeof(QUADcal));
  QUADcalTable[b]->ResScale = resetScale ? QUADresSCALEdefault : sf;
}

// Returns the board index for a module number, or -1 with the NAK already sent.
static int QUADcalBoard(int Module)
{
  int b;

  if((b = RFAmodule2board(Module)) == -1) return -1;
  // A NULL table means no QUAD module is present on this board, or allocation failed at
  // init. Either way the calibration and scan commands are not available for it.
  if(QUADcalTable[b] == NULL)
  {
    SetErrorCode(ERR_BADARG);
    SendNAK;
    return -1;
  }
  return b;
}

static int QUADcalBoardStr(char *Module)
{
  String token = Module;
  return QUADcalBoard(token.toInt());
}

// ---------------------------------------------------------------------------------------
// Interpolation
// ---------------------------------------------------------------------------------------

// Linear interpolation of y as a function of x, using the table's Actual[] as x and the
// supplied array as y. Extrapolates from the first or last segment outside the table.
static float QUADcalInterp(QUADcal *cal, const float *y, float x)
{
  int n = cal->NumPoints;

  if(n <= 0) return 0;
  if(n == 1) return y[0];
  // Below the table, extrapolate using the first segment
  if(x <= cal->Actual[0])
  {
    float span = cal->Actual[1] - cal->Actual[0];
    if(span == 0) return y[0];
    return y[0] + (x - cal->Actual[0]) * (y[1] - y[0]) / span;
  }
  // Above the table, extrapolate using the last segment
  if(x >= cal->Actual[n-1])
  {
    float span = cal->Actual[n-1] - cal->Actual[n-2];
    if(span == 0) return y[n-1];
    return y[n-1] + (x - cal->Actual[n-1]) * (y[n-1] - y[n-2]) / span;
  }
  // Inside the table, find the bracketing segment
  for(int i = 0; i < n-1; i++)
  {
    if((x >= cal->Actual[i]) && (x <= cal->Actual[i+1]))
    {
      float span = cal->Actual[i+1] - cal->Actual[i];
      if(span == 0) return y[i];
      return y[i] + (x - cal->Actual[i]) * (y[i+1] - y[i]) / span;
    }
  }
  return y[n-1];
}

void QUADcalApply(int brd, float actual, float *commanded, float *delta)
{
  QUADcal *cal = QUADcalTable[brd];

  if((cal == NULL) || (!cal->Enabled) || (cal->NumPoints <= 0))
  {
    *commanded = actual;
    *delta     = 0;
    return;
  }
  if(cal->NumPoints == 1)
  {
    // A single point can only supply a constant offset, there is no slope to work with
    *commanded = actual + (cal->Measured[0] - cal->Actual[0]);
    *delta     = cal->Delta[0];
  }
  else
  {
    *commanded = QUADcalInterp(cal, cal->Measured, actual);
    *delta     = QUADcalInterp(cal, cal->Delta, actual);
  }
  // Extrapolation of the commanded m/z is unbounded, so keep it positive. The delta is
  // bounded downstream by the 18 bit DAC clamp in Set_18bitDAC.
  if(*commanded < 1.0) *commanded = 1.0;
}

// Resolution scaling, see the note in QUADscan.h.
// S, the amu of peak width per amu of Res: ResScale / (0.126 * K). K is limited to 1..10 by
// SRFAK, an invalid K falls back to the theoretical value so this can not divide by zero.
float QUADresSensitivity(int brd)
{
  float K  = RFAarray[brd]->K;
  float sf = QUADresSCALEdefault;

  if(isnan(K) || (K < 1.0)) K = QUADkTHEORY;
  if(QUADcalTable[brd] != NULL) sf = QUADcalTable[brd]->ResScale;
  return sf / (QUADresWIDTH * K);
}

// The Res QUADupdate uses: Res / S, so Res is the peak width in amu. Applied the same way with
// or without the table so every scan path gives the same DC.
float QUADresEffective(int brd, float res)
{
  return res / QUADresSensitivity(brd);
}

bool QUADcalRangeOK(int brd, float startMZ, float stopMZ)
{
  QUADcal *cal = QUADcalTable[brd];
  float    lo, hi, span, margin;

  if((cal == NULL) || (!cal->Enabled) || (cal->NumPoints <= 1)) return true;
  lo   = cal->Actual[0];
  hi   = cal->Actual[cal->NumPoints-1];
  span = hi - lo;
  if(span <= 0) return true;
  margin = span * QUADcalEXTRAP;
  if((startMZ < (lo - margin)) || (startMZ > (hi + margin))) return false;
  if((stopMZ  < (lo - margin)) || (stopMZ  > (hi + margin))) return false;
  return true;
}

// ---------------------------------------------------------------------------------------
// Persistence
// ---------------------------------------------------------------------------------------

void QUADcalSave(int Module)
{
  int           b;
  QUADcalRecord rec;

  if((b = QUADcalBoard(Module)) == -1) return;
  memset(&rec, 0, sizeof(QUADcalRecord));
  rec.Signature = QUADcalSIG;
  rec.Size      = sizeof(QUADcalRecord);
  rec.Version   = QUADcalVERSION;
  rec.NumPoints = QUADcalTable[b]->NumPoints;
  rec.Enabled   = QUADcalTable[b]->Enabled;
  for(int i = 0; i < QUADcalMAX; i++)
  {
    rec.Actual[i]   = QUADcalTable[b]->Actual[i];
    rec.Measured[i] = QUADcalTable[b]->Measured[i];
    rec.Delta[i]    = QUADcalTable[b]->Delta[i];
  }
  rec.ResScale = QUADcalTable[b]->ResScale;
  rec.CRC = QUADcalCRC((uint8_t *)&rec, QUADcalCRCLEN);
  // The module EEPROMs share TWI addresses between the two board slots; the hardware board
  // select line is what disambiguates them. Without this the write lands on whichever board
  // happens to be selected. Same requirement as SaveRFAsettings/RestoreRFAsettings.
  SelectBoard(b);
  if(WriteEEPROM(&rec, RFAarray[b]->EEPROMadr, QUADcalEEPROMOFFSET, sizeof(QUADcalRecord)) == 0)
  {
    // Read back and verify. WriteEEPROM returns success as long as the device ACKs, which
    // it will do even when the data does not land where intended, so an ACK from the write
    // alone is not evidence that anything was stored.
    QUADcalRecord chk;
    if(ReadEEPROM(&chk, RFAarray[b]->EEPROMadr, QUADcalEEPROMOFFSET, sizeof(QUADcalRecord)) == 0)
    {
      if((chk.Signature == QUADcalSIG) &&
         (chk.CRC == QUADcalCRC((uint8_t *)&chk, QUADcalCRCLEN)))
      {
        SendACK;
        return;
      }
    }
  }
  SetErrorCode(ERR_EEPROMWRITE);
  SendNAK;
}

// Load the record for a board. Returns true if a valid record was found. Does not send an
// ACK or NAK; used both by the host command and by QUADcalInit.
//
// A version 1 record (older firmware, no resolution scaling) is accepted with ResScale 1;
// SAVEQCAL then writes it as version 2. Its deltas were tuned with the unscaled resolution, so
// the table should be recalibrated.
static bool QUADcalLoad(int b)
{
  union
  {
    QUADcalRecord   v2;
    QUADcalRecordV1 v1;
  } rec;
  float resscale;

  // Board select is required before any module EEPROM access, see QUADcalSave
  SelectBoard(b);
  if(ReadEEPROM(&rec, RFAarray[b]->EEPROMadr, QUADcalEEPROMOFFSET, sizeof(QUADcalRecord)) != 0) return false;
  if(rec.v2.Signature != QUADcalSIG) return false;
  if((rec.v2.Version == QUADcalVERSION) && (rec.v2.Size == (int16_t)sizeof(QUADcalRecord)))
  {
    if(rec.v2.CRC != QUADcalCRC((uint8_t *)&rec.v2, QUADcalCRCLEN)) return false;
    resscale = rec.v2.ResScale;
  }
  else if((rec.v1.Version == QUADcalVERSION1) && (rec.v1.Size == (int16_t)sizeof(QUADcalRecordV1)))
  {
    if(rec.v1.CRC != QUADcalCRC((uint8_t *)&rec.v1, QUADcalCRCLENV1)) return false;
    resscale = QUADresSCALEdefault;
  }
  else return false;
  // Range check what came out of EEPROM before trusting it. The common fields are at the same
  // offsets in both versions.
  if((rec.v2.NumPoints < 0) || (rec.v2.NumPoints > QUADcalMAX)) return false;
  if(isnan(resscale) || (resscale < QUADresSCALEmin) || (resscale > QUADresSCALEmax)) resscale = QUADresSCALEdefault;
  QUADcalTable[b]->NumPoints = rec.v2.NumPoints;
  QUADcalTable[b]->Enabled   = rec.v2.Enabled;
  for(int i = 0; i < QUADcalMAX; i++)
  {
    QUADcalTable[b]->Actual[i]   = rec.v2.Actual[i];
    QUADcalTable[b]->Measured[i] = rec.v2.Measured[i];
    QUADcalTable[b]->Delta[i]    = rec.v2.Delta[i];
  }
  QUADcalTable[b]->ResScale = resscale;
  return true;
}

void QUADcalRestore(int Module)
{
  int b;

  if((b = QUADcalBoard(Module)) == -1) return;
  if(QUADcalLoad(b))
  {
    SendACK;
    return;
  }
  SetErrorCode(ERR_EEPROMREAD);
  SendNAK;
}

void QUADcalInit(int brd)
{
  if((brd < 0) || (brd > 1)) return;
  if(RFAarray[brd] == NULL) return;
  // Any revision: the calibration table and scan parameters are m/z arithmetic only, with
  // no dependency on which DAC hardware RFAsetScanPoint ends up driving for this module.
  if(QUADcalTable[brd] == NULL) QUADcalTable[brd] = new QUADcal;
  if(QUADcalTable[brd] == NULL) return;
  QUADcalClear(brd, true);
  QUADscanParmsInit(brd);
  // A module that has never been calibrated simply has no record; that is not an error
  QUADcalLoad(brd);
}

// ---------------------------------------------------------------------------------------
// Host commands
// ---------------------------------------------------------------------------------------

void QUADcalSetEnable(char *Module, char *value)
{
  int    b;
  String token;

  if((b = QUADcalBoardStr(Module)) == -1) return;
  token = value;
  if(token == "TRUE") QUADcalTable[b]->Enabled = true;
  else if(token == "FALSE") QUADcalTable[b]->Enabled = false;
  else BADARG;
  SendACK;
}

void QUADcalGetEnable(int Module)
{
  int b;

  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if(QUADcalTable[b]->Enabled) serial->println("TRUE");
  else serial->println("FALSE");
}

void QUADcalSetNum(int Module, int num)
{
  int b;

  if((b = QUADcalBoard(Module)) == -1) return;
  if((num < 0) || (num > QUADcalMAX)) BADARG;
  // Reducing the count leaves the higher rows in place but unused. Setting 0 clears the
  // table outright so a stale calibration cannot be resurrected by raising the count. The
  // resolution scale is kept.
  if(num == 0) QUADcalClear(b, false);
  else QUADcalTable[b]->NumPoints = num;
  SendACK;
}

void QUADcalGetNum(int Module)
{
  int b;

  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  serial->println(QUADcalTable[b]->NumPoints);
}

// SQCPNT,module,index,actual,measured,delta
//
// Index is 1 based to match the row numbering the operator sees in the calibration
// procedure. Actual[] must stay strictly ascending: the manual tells the user to enter
// rows in ascending order, but a mis-ordered table interpolates silently wrong, so this
// verifies rather than trusts.
void QUADcalSetPoint(void)
{
  int   module,index,b,i;
  float actual,measured,delta;

  while(true)
  {
    if(!valueFromCommandLine(&module,1,2)) break;
    if(!valueFromCommandLine(&index,1,QUADcalMAX)) break;
    if(!valueFromCommandLine(&actual,1,100000)) break;
    if(!valueFromCommandLine(&measured,1,100000)) break;
    if(!valueFromCommandLine(&delta,-100,100)) break;
    if((b = QUADcalBoard(module)) == -1) return;
    i = index - 1;
    if(i >= QUADcalMAX) break;
    // Verify ordering against the neighbouring rows that are in use
    if((i > 0) && (i < QUADcalTable[b]->NumPoints) && (actual <= QUADcalTable[b]->Actual[i-1])) break;
    if((i < (QUADcalTable[b]->NumPoints - 1)) && (actual >= QUADcalTable[b]->Actual[i+1])) break;
    QUADcalTable[b]->Actual[i]   = actual;
    QUADcalTable[b]->Measured[i] = measured;
    QUADcalTable[b]->Delta[i]    = delta;
    // Growing the table one row at a time is the normal calibration workflow
    if(index > QUADcalTable[b]->NumPoints) QUADcalTable[b]->NumPoints = index;
    SendACK;
    return;
  }
  BADARG;
}

void QUADcalGetPoint(int Module, int index)
{
  int b,i;

  if((b = QUADcalBoard(Module)) == -1) return;
  if((index < 1) || (index > QUADcalMAX)) BADARG;
  i = index - 1;
  SendACKonly;
  if(SerialMute) return;
  serial->print(QUADcalTable[b]->Actual[i],4);   serial->print(",");
  serial->print(QUADcalTable[b]->Measured[i],4); serial->print(",");
  serial->println(QUADcalTable[b]->Delta[i],4);
}

void QUADcalReport(int Module)
{
  int b;

  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  serial->print("QUAD mass calibration, module ");
  serial->print(Module);
  serial->print(", ");
  if(QUADcalTable[b]->Enabled) serial->println("enabled");
  else serial->println("disabled");
  serial->print("  Resolution: scale "); serial->print(QUADcalTable[b]->ResScale,4);
  serial->print(", sensitivity "); serial->print(QUADresSensitivity(b),4);
  serial->print(" amu/amu, Res "); serial->print(RFAarray[b]->Res,3);
  serial->print(" applied as "); serial->println(QUADresEffective(b, RFAarray[b]->Res),3);
  if(QUADcalTable[b]->NumPoints <= 0)
  {
    serial->println("  Table is empty");
    return;
  }
  serial->println("  Row      Actual    Measured       Delta");
  for(int i = 0; i < QUADcalTable[b]->NumPoints; i++)
  {
    serial->print("  ");
    if((i+1) < 10) serial->print(" ");
    serial->print(i+1);
    serial->print("  ");
    serial->print(QUADcalTable[b]->Actual[i],4);   serial->print("  ");
    serial->print(QUADcalTable[b]->Measured[i],4); serial->print("  ");
    serial->println(QUADcalTable[b]->Delta[i],4);
  }
}


// Resolution scaling commands. Changes take effect at the next m/z update (RFAQUPDATE, a scan
// point, the front panel Update).
//
// SQCRSF,module,scale sets ResScale, the measured correction to the theoretical sensitivity
void QUADcalSetResScale(char *Module, char *value)
{
  int   b;
  float v;
  String token = value;

  if((b = QUADcalBoardStr(Module)) == -1) return;
  v = token.toFloat();
  if(isnan(v) || (v < QUADresSCALEmin) || (v > QUADresSCALEmax)) BADARG;
  QUADcalTable[b]->ResScale = v;
  QUADupdate(b);
  SendACK;
}

void QUADcalGetResScale(int Module)
{
  int b;

  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  serial->println(QUADcalTable[b]->ResScale,4);
}

// GQCRAPP,module returns the Res QUADupdate applies, Res / S, for a diagnostics display
void QUADcalGetResApplied(int Module)
{
  int b;

  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  serial->println(QUADresEffective(b, RFAarray[b]->Res),3);
}

// ---------------------------------------------------------------------------------------
// Scan parameter commands
// ---------------------------------------------------------------------------------------

static bool QUADscanFloatArg(char *value, float *f, float ll, float ul)
{
  String token = value;
  float  v = token.toFloat();

  if((v < ll) || (v > ul)) return false;
  *f = v;
  return true;
}

// Start and stop must be within the module's programmable m/z limits (SRFAMZMIN/SRFAMZMAX).
// QUADscanGo checks them again in case the limits were changed after they were set.
void QUADscanSetStart(char *Module, char *value)
{
  int   b;
  float v;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  if(!QUADscanFloatArg(value, &v, RFAmzLIMITlow, RFAmzLIMIThigh)) BADARG;
  if(!RFAmzInRange(b, v)) BADARG;
  QUADscanP[b]->StartMZ = v;
  SendACK;
}
void QUADscanGetStart(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->StartMZ,4);
}
void QUADscanSetStop(char *Module, char *value)
{
  int   b;
  float v;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  if(!QUADscanFloatArg(value, &v, RFAmzLIMITlow, RFAmzLIMIThigh)) BADARG;
  if(!RFAmzInRange(b, v)) BADARG;
  QUADscanP[b]->StopMZ = v;
  SendACK;
}
void QUADscanGetStop(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->StopMZ,4);
}
void QUADscanSetStep(char *Module, char *value)
{
  int b;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  if(!QUADscanFloatArg(value, &QUADscanP[b]->StepMZ, -10000, 10000)) BADARG;
  if(QUADscanP[b]->StepMZ == 0) BADARG;
  SendACK;
}
void QUADscanGetStep(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->StepMZ,4);
}
void QUADscanSetDwell(int Module, int value)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  if((value < 0) || (value > 1000)) BADARG;
  QUADscanP[b]->Dwell = value;
  SendACK;
}
void QUADscanGetDwell(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->Dwell);
}
void QUADscanSetNumScans(int Module, int value)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  if((value < 1) || (value > 10000)) BADARG;
  QUADscanP[b]->NumScans = value;
  SendACK;
}
void QUADscanGetNumScans(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->NumScans);
}
void QUADscanSetTrig(char *Module, char *value)
{
  int    b;
  String token;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  token = value;
  if(token == "TRUE") QUADscanP[b]->TrigOutEna = true;
  else if(token == "FALSE") QUADscanP[b]->TrigOutEna = false;
  else BADARG;
  SendACK;
}
void QUADscanGetTrig(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  if(QUADscanP[b]->TrigOutEna) serial->println("TRUE");
  else serial->println("FALSE");
}
// Chan is 'A' thru 'P', matching SetOutput/ClearOutput in Hardware.cpp, or "NA" to disable.
// Validated directly rather than through the DOlist/FindInList front panel helpers in
// Dialog.cpp, so this file does not have to pull in the menu/display headers for one field.
void QUADscanSetStartPin(char *Module, char *value)
{
  int    b;
  String token;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  token = value;
  if(token == "NA") strcpy(QUADscanP[b]->StartPin, "NA");
  else if((value[0] >= 'A') && (value[0] <= 'P') && (value[1] == 0))
  {
    QUADscanP[b]->StartPin[0] = value[0];
    QUADscanP[b]->StartPin[1] = 0;
  }
  else BADARG;
  SendACK;
}
void QUADscanGetStartPin(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->StartPin);
}
void QUADscanSetAcqEna(char *Module, char *value)
{
  int    b;
  String token;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  token = value;
  if(token == "TRUE") QUADscanP[b]->AcqEna = true;
  else if(token == "FALSE") QUADscanP[b]->AcqEna = false;
  else BADARG;
  SendACK;
}
void QUADscanGetAcqEna(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  if(QUADscanP[b]->AcqEna) serial->println("TRUE");
  else serial->println("FALSE");
}
// Only takes effect when AcqEna is FALSE; framing is always sent when the ADC is in use.
void QUADscanSetFrame(char *Module, char *value)
{
  int    b;
  String token;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  token = value;
  if(token == "FRAME") QUADscanP[b]->FrameOnNoAcq = true;
  else if(token == "NONE") QUADscanP[b]->FrameOnNoAcq = false;
  else BADARG;
  SendACK;
}
void QUADscanGetFrame(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  if(QUADscanP[b]->FrameOnNoAcq) serial->println("FRAME");
  else serial->println("NONE");
}

// Acquisition source, ADC, ELECT or COUNT. ELECT triggers an IsolatedElectrometer on TWI1 and reads its burst
// sum. COUNT triggers a QUADcount pulse counter on TWI1 and reads its gate count.
void QUADscanSetSrc(char *Module, char *value)
{
  int    b;
  String token;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  token = value;
  if(token == "ADC") QUADscanP[b]->AcqSrc = QUADsrcADC;
  else if(token == "ELECT") QUADscanP[b]->AcqSrc = QUADsrcELECT;
  else if(token == "COUNT") QUADscanP[b]->AcqSrc = QUADsrcCOUNT;
  else BADARG;
  // A source change ends any host driven (RFAACQ) electrometer scan in progress
  QUADelectHostReset(b);
  SendACK;
}
void QUADscanGetSrc(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  if(QUADscanP[b]->AcqSrc == QUADsrcELECT) serial->println("ELECT");
  else if(QUADscanP[b]->AcqSrc == QUADsrcCOUNT) serial->println("COUNT");
  else serial->println("ADC");
}
void QUADscanSetElectAdd(int Module, int value)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  if((value < 8) || (value > 119)) BADARG;
  QUADscanP[b]->ElectAdd = value;
  QUADelectHostReset(b);
  SendACK;
}
void QUADscanGetElectAdd(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->ElectAdd);
}
void QUADscanSetCountAdd(int Module, int value)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  if((value < 8) || (value > 119)) BADARG;
  QUADscanP[b]->CountAdd = value;
  QUADelectHostReset(b);
  SendACK;
}
void QUADscanGetCountAdd(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->CountAdd);
}
void QUADscanSetElectTrig(char *Module, char *value)
{
  int    b;
  String token;
  if((b = QUADcalBoardStr(Module)) == -1) return;
  token = value;
  if(token == "HW") QUADscanP[b]->ElectHW = true;
  else if(token == "TWI") QUADscanP[b]->ElectHW = false;
  else BADARG;
  QUADelectHostReset(b);
  SendACK;
}
void QUADscanGetElectTrig(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  if(QUADscanP[b]->ElectHW) serial->println("HW");
  else serial->println("TWI");
}
void QUADscanSetElectTmo(int Module, int value)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  if((value < 10) || (value > 60000)) BADARG;
  QUADscanP[b]->ElectTmo = value;
  SendACK;
}
void QUADscanGetElectTmo(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->println(QUADscanP[b]->ElectTmo);
}
// Prepares the electrometer, or the QUADcount counter, for a host driven (RFAACQ) scan: runs the
// preflight and clears any pending result. The host sends this once before the first RFAACQ of every scan.
void QUADscanElectInit(int Module)
{
  int b,err;
  if((b = QUADcalBoard(Module)) == -1) return;
  if(!QUADsrcIsTWI(QUADscanP[b]->AcqSrc)) BADARG;
  QUADelectHostReset(b);
  if((err = QUADelectPreflight(b)) != 0) { SetErrorCode(err); SendNAK; return; }
  electHostReady[b] = true;
  SendACK;
}

// Reports everything the scan will use, including the ADC settings. Those are global and
// are set by commands outside this module, so a user who changed ADCnumsamples for some
// other purpose would otherwise get a silently different acquisition time per point.
void QUADscanStatus(int Module)
{
  int b,n;

  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  n = QUADscanPointCount(b);
  serial->print("QUAD scan, module "); serial->println(Module);
  serial->print("  Start m/z      "); serial->println(QUADscanP[b]->StartMZ,4);
  serial->print("  Stop m/z       "); serial->println(QUADscanP[b]->StopMZ,4);
  serial->print("  m/z limits     "); serial->print(RFAmzMin[b]); serial->print(" to "); serial->println(RFAmzMax[b]);
  serial->print("  Step m/z       "); serial->println(QUADscanP[b]->StepMZ,4);
  serial->print("  Dwell, mS      "); serial->println(QUADscanP[b]->Dwell);
  serial->print("  Num scans      "); serial->println(QUADscanP[b]->NumScans);
  serial->print("  Trigger output ");
  if(QUADscanP[b]->TrigOutEna) serial->println("TRUE"); else serial->println("FALSE");
  serial->print("  Start pin      "); serial->println(QUADscanP[b]->StartPin);
  serial->print("  ADC acquire    ");
  if(QUADscanP[b]->AcqEna) serial->println("TRUE");
  else
  {
    serial->println("FALSE  <- external DAQ mode, MIPS ADC not used");
    serial->print("  Frame on no acq ");
    if(QUADscanP[b]->FrameOnNoAcq) serial->println("FRAME"); else serial->println("NONE");
  }
  serial->print("  Points         ");
  if(n == -1) serial->println("INVALID, check start/stop/step");
  else if(n > QUADscanMAXPOINTS) { serial->print(n); serial->print(" EXCEEDS LIMIT OF "); serial->println(QUADscanMAXPOINTS); }
  else serial->println(n);
  serial->print("  Acquire source ");
  if(QUADscanP[b]->AcqSrc == QUADsrcELECT)
  {
    serial->println("ELECT, IsolatedElectrometer on TWI1");
    serial->print("  Elect address  "); serial->println(QUADscanP[b]->ElectAdd);
    serial->print("  Elect trigger  "); serial->println(QUADscanP[b]->ElectHW ? "HW, LT pin" : "TWI");
    serial->print("  Elect timeout  "); serial->println(QUADscanP[b]->ElectTmo);
    serial->println("  Acquire time is set by the electrometer SNUMP and SSRATE");
  }
  else if(QUADscanP[b]->AcqSrc == QUADsrcCOUNT)
  {
    serial->println("COUNT, QUADcount pulse counter on TWI1");
    serial->print("  Count address  "); serial->println(QUADscanP[b]->CountAdd);
    serial->print("  Count trigger  "); serial->println(QUADscanP[b]->ElectHW ? "HW, LT pin" : "TWI");
    serial->print("  Count timeout  "); serial->println(QUADscanP[b]->ElectTmo);
    serial->println("  Acquire time is the QUADcount GATE_LEN register (10 nS clocks)");
  }
  else
  {
    serial->println("  ADC settings are global, set with the ADC commands:");
    serial->print("  ADC channel    "); serial->println(ADCchannel);
    serial->print("  ADC samples    "); serial->println(ADCnumsamples);
    serial->print("  ADC rate, Hz   "); serial->println(ADCrate);
    if(ADCrate > 0)
    {
      float acq = (float)ADCnumsamples * 1000.0 / (float)ADCrate;   // mS per point
      serial->print("  Acquire, mS    "); serial->println(acq,3);
      if(n > 0)
      {
        serial->print("  Est scan, S    ");
        serial->println(((acq + QUADscanP[b]->Dwell) * n * QUADscanP[b]->NumScans) / 1000.0,2);
      }
    }
  }
  serial->print("  Cal table      ");
  if((QUADcalTable[b]->Enabled) && (QUADcalTable[b]->NumPoints > 0))
  {
    serial->print("enabled, "); serial->print(QUADcalTable[b]->NumPoints); serial->println(" points");
    serial->print("  Cal m/z range  ");
    serial->print(QUADcalTable[b]->Actual[0],2); serial->print(" to ");
    serial->println(QUADcalTable[b]->Actual[QUADcalTable[b]->NumPoints-1],2);
    // Show what the table does at the scan endpoints, so a wrong table is visible before
    // a scan is run rather than after the spectrum comes out shifted.
    float c1,d1,c2,d2;
    QUADcalApply(b, QUADscanP[b]->StartMZ, &c1, &d1);
    QUADcalApply(b, QUADscanP[b]->StopMZ,  &c2, &d2);
    // Show the requested value alongside the commanded one, so extrapolation outside the
    // table is obvious rather than something the operator has to work out.
    serial->print("  Start  "); serial->print(QUADscanP[b]->StartMZ,2);
    serial->print(" -> cmd "); serial->print(c1,3);
    serial->print(", delta "); serial->print(d1,4);
    if((QUADscanP[b]->StartMZ < QUADcalTable[b]->Actual[0]) ||
       (QUADscanP[b]->StartMZ > QUADcalTable[b]->Actual[QUADcalTable[b]->NumPoints-1]))
         serial->println("  (extrapolated)");
    else serial->println("");
    serial->print("  Stop   "); serial->print(QUADscanP[b]->StopMZ,2);
    serial->print(" -> cmd "); serial->print(c2,3);
    serial->print(", delta "); serial->print(d2,4);
    if((QUADscanP[b]->StopMZ < QUADcalTable[b]->Actual[0]) ||
       (QUADscanP[b]->StopMZ > QUADcalTable[b]->Actual[QUADcalTable[b]->NumPoints-1]))
         serial->println("  (extrapolated)");
    else serial->println("");
    if(!QUADcalRangeOK(b, QUADscanP[b]->StartMZ, QUADscanP[b]->StopMZ))
      serial->println("  WARNING: scan range too far outside the cal table, QSCAN will reject");
  }
  else serial->println("disabled");
  // State that QSCAN requires. A scan will not run without these and the status report is
  // where that should be visible, not in a GERR round trip after a failed QSCAN.
  serial->print("  Module enabled ");
  if(RFAarray[b]->Enabled) serial->println("TRUE"); else serial->println("FALSE  <- QSCAN will reject");
  serial->print("  Main power     ");
  if(MIPSconfigData.PowerEnable) serial->println("ON"); else serial->println("OFF    <- QSCAN will reject");
  // Rev 3 always passes this; Rev 1/2 needs DCBchan (SRFADCCH) pointed at a present DC
  // bias board or resolving DC never moves during the scan.
  serial->print("  Resolving DC   ");
  if(RFAarray[b]->Rev == 3) serial->println("on board, rev 3");
  else if(RFAresolvingDCReady(b)) { serial->print("DC bias chan "); serial->println(RFAarray[b]->DCBchan); }
  else serial->println("NOT CONFIGURED  <- QSCAN will reject, set with SRFADCCH");
}

// Command table
const Commands QUADscanCmdArray[] = {
// Start of command block
//
// QUAD mass calibration table commands. Work on any QUAD module revision; all of these
// NAK with error 2 if no QUAD module is present on the selected board. Module is 1 or 2.
//
  {"SQCENA",  CMDfunctionStr, 2, (char *)QUADcalSetEnable},   // Set the QUAD mass cal table enable, module,TRUE|FALSE
  {"GQCENA",  CMDfunction, 1, (char *)QUADcalGetEnable},      // Return the QUAD mass cal table enable flag
  {"SQCNUM",  CMDfunction, 2, (char *)QUADcalSetNum},         // Set number of cal points, module,num. Range 0 to 10,
                                                             // 0 clears the table
  {"GQCNUM",  CMDfunction, 1, (char *)QUADcalGetNum},         // Return number of cal points
  {"SQCPNT",  CMDfunctionLine, 0, (char *)QUADcalSetPoint},   // Set a cal row, module,index,actual,measured,delta.
                                                             // Index is 1 based, 1 to 10. Actual and measured are m/z,
                                                             // 1 to 100000. Delta is the resolving DC offset in volts,
                                                             // -100 to 100. Actual must stay strictly ascending with
                                                             // index or the command NAKs
  {"GQCPNT",  CMDfunction, 2, (char *)QUADcalGetPoint},       // Return a cal row, module,index. Returns
                                                             // actual,measured,delta
  {"RQCAL",   CMDfunction, 1, (char *)QUADcalReport},         // Report the whole cal table in readable form
  {"SAVEQCAL",   CMDfunction, 1, (char *)QUADcalSave},        // Save the cal table to the module EEPROM. The table is
                                                             // not included in the SAVE command
  {"RESTOREQCAL",CMDfunction, 1, (char *)QUADcalRestore},     // Restore the cal table from the module EEPROM
  {"SQCRSF",  CMDfunctionStr, 2, (char *)QUADcalSetResScale}, // Set the resolution scale factor, module,scale. 0.1 to 10,
                                                             // default 1. Measured correction to the theoretical
                                                             // sensitivity 1/(0.126*K). Saved by SAVEQCAL, not reset
                                                             // by SQCNUM 0
  {"GQCRSF",  CMDfunction, 1, (char *)QUADcalGetResScale},    // Return the resolution scale factor
  {"GQCRAPP", CMDfunction, 1, (char *)QUADcalGetResApplied},  // Return the resolution actually applied, Res / S, module
//
// QUAD scan commands. The scan parameters below are RAM only and are not saved by SAVE or
// SAVEQCAL; they return to their defaults on reset.
//
  {"SQSSTRT", CMDfunctionStr, 2, (char *)QUADscanSetStart},   // Set the scan start m/z, module,mz. Range 1 to 100000,
                                                             // default 50
  {"GQSSTRT", CMDfunction, 1, (char *)QUADscanGetStart},      // Return the scan start m/z
  {"SQSSTOP", CMDfunctionStr, 2, (char *)QUADscanSetStop},    // Set the scan stop m/z, module,mz. Range 1 to 100000,
                                                             // default 500
  {"GQSSTOP", CMDfunction, 1, (char *)QUADscanGetStop},       // Return the scan stop m/z
  {"SQSSTEP", CMDfunctionStr, 2, (char *)QUADscanSetStep},    // Set the scan step size in m/z, module,step. Range
                                                             // -10000 to 10000 excluding 0, default 1. The sign must
                                                             // move start towards stop, so a descending scan needs a
                                                             // negative step
  {"GQSSTEP", CMDfunction, 1, (char *)QUADscanGetStep},       // Return the scan step size
  {"SQSDWELL",CMDfunction, 2, (char *)QUADscanSetDwell},      // Set the per point settle time, module,mS. Range 0 to
                                                             // 1000, default 2. This is the settling window before
                                                             // acquisition starts, and the streaming of the previous
                                                             // point happens inside it. Total time per point is the
                                                             // dwell plus the ADC acquisition time
  {"GQSDWELL",CMDfunction, 1, (char *)QUADscanGetDwell},      // Return the per point settle time in mS
  {"SQSNUM",  CMDfunction, 2, (char *)QUADscanSetNumScans},   // Set the number of scans, module,num. Range 1 to 10000,
                                                             // default 1
  {"GQSNUM",  CMDfunction, 1, (char *)QUADscanGetNumScans},   // Return the number of scans
  {"SQSTRIG", CMDfunctionStr, 2, (char *)QUADscanSetTrig},    // Drive TRGOUT during a scan, module,TRUE|FALSE.
                                                             // Default FALSE. Intended for scope verification of the
                                                             // per point timing
  {"GQSTRIG", CMDfunction, 1, (char *)QUADscanGetTrig},       // Return the TRGOUT during scan flag
  {"SQSSTPIN",CMDfunctionStr, 2, (char *)QUADscanSetStartPin},// Output pulsed once at the start of every scan,
                                                             // module,chan. Chan is A thru P, or NA to disable.
                                                             // Default NA. Fixed brief pulse, see
                                                             // QUADscanSTARTPULSEuS in QUADscan.cpp
  {"GQSSTPIN",CMDfunction, 1, (char *)QUADscanGetStartPin},   // Return the start-of-scan pulse output channel
  {"SQSADCENA",CMDfunctionStr, 2, (char *)QUADscanSetAcqEna}, // Use the MIPS ADC to acquire and stream each
                                                             // point, module,TRUE|FALSE. Default TRUE. FALSE
                                                             // steps through m/z on the dwell timer only and
                                                             // never touches the ADC, for a scan driven by an
                                                             // external DAQ system synced off SQSSTPIN/SQSTRIG.
                                                             // See SQSFRAME for what, if anything, still streams
  {"GQSADCENA",CMDfunction, 1, (char *)QUADscanGetAcqEna},    // Return the ADC acquire enable flag
  {"SQSFRAME",CMDfunctionStr, 2, (char *)QUADscanSetFrame},   // When SQSADCENA is FALSE, module,FRAME|NONE
                                                             // selects whether the header/trailer framing is
                                                             // still streamed with no point payload (FRAME,
                                                             // default) or nothing is streamed at all (NONE).
                                                             // Ignored, framing is always sent, when SQSADCENA
                                                             // is TRUE
  {"GQSFRAME",CMDfunction, 1, (char *)QUADscanGetFrame},      // Return the no-acquire framing mode
  {"SQSSRC",  CMDfunctionStr, 2, (char *)QUADscanSetSrc},     // Set the acquisition source, module,ADC|ELECT|COUNT. Default ADC.
                                                             // ELECT triggers an IsolatedElectrometer in triggered burst
                                                             // mode (its mode 1) and streams its burst sum. The burst
                                                             // length and rate come from the electrometer SNUMP and SSRATE.
                                                             // COUNT triggers a QUADcount pulse counter and streams its
                                                             // gate count; the gate length is its GATE_LEN register.
                                                             // SQSETRG, SQSETMO and SQSEINIT apply to COUNT as well
  {"GQSSRC",  CMDfunction, 1, (char *)QUADscanGetSrc},        // Return the acquisition source
  {"SQSEADD", CMDfunction, 2, (char *)QUADscanSetElectAdd},   // Set the electrometer TWI1 address, module,add. Decimal,
                                                             // 8 to 119, default 32 (0x20)
  {"GQSEADD", CMDfunction, 1, (char *)QUADscanGetElectAdd},   // Return the electrometer TWI1 address
  {"SQSCADD", CMDfunction, 2, (char *)QUADscanSetCountAdd},   // Set the QUADcount TWI1 address, module,add. Decimal,
                                                             // 8 to 119, default 40 (0x28)
  {"GQSCADD", CMDfunction, 1, (char *)QUADscanGetCountAdd},   // Return the QUADcount TWI1 address
  {"SQSETRG", CMDfunctionStr, 2, (char *)QUADscanSetElectTrig},// Set how the electrometer is triggered, module,HW|TWI.
                                                             // HW (default) pulses LT, pin 13, wired to the electrometer
                                                             // TRIGIN. TWI sends the electrometer software trigger
  {"GQSETRG", CMDfunction, 1, (char *)QUADscanGetElectTrig},  // Return the electrometer trigger method
  {"SQSETMO", CMDfunction, 2, (char *)QUADscanSetElectTmo},   // Set the max mS to wait for the electrometer to finish a
                                                             // point, module,mS. Range 10 to 60000, default 1000
  {"GQSETMO", CMDfunction, 1, (char *)QUADscanGetElectTmo},   // Return the electrometer timeout
  {"GQSESTAT",CMDfunction, 1, (char *)QUADscanGetElectStat},  // Electrometer timing since the last scan start, module. Returns points,trigUs,waitUs,
                                                             // completeUs,polls,readUs,readMaxUs,retries,fails. Microseconds, last point. completeUs is the
                                                             // trigger to completion time; retries and fails count failed TWI reads
  {"GQSESUM",CMDfunction, 1, (char *)QUADscanGetElectSummary},// Electrometer averages over the whole scan, module. Returns points,avgCompleteUs,minCompleteUs,
                                                             // maxCompleteUs,avgWaitUs,avgPolls x100,maxPolls,points needing more than one poll
  {"SQSEINIT",CMDfunction, 1, (char *)QUADscanElectInit},     // Prepare the electrometer for a host driven RFAACQ scan,
                                                             // module. Checks it is in mode 1 and armed (COUNT: checks
                                                             // the QUADcount answers and arms it). Send once before
                                                             // the first RFAACQ of each scan
  {"QSCANSTAT",CMDfunction, 1, (char *)QUADscanStatus},       // Report the scan parameters, the global ADC settings the
                                                             // scan will use, the computed point count and estimated
                                                             // scan time, and what the cal table does at the scan
                                                             // endpoints. Run this before QSCAN
  {"QSCAN",   CMDfunction, 1, (char *)QUADscanGo},            // Run the scan and stream the result as binary. This
                                                             // command blocks: no other command is processed until the
                                                             // scan finishes. Send ESC, 0x1B, to abort. See the QUAD
                                                             // scan section of the manual for the stream format
// End of table marker
  {0},
};

CommandList QUADscanCmdList = { (Commands *)QUADscanCmdArray, NULL };

// =======================================================================================
// Scan engine
//
// The scan blocks. RFA_loop does not run for its duration, which removes any possibility
// of the 10Hz loop's change detection fighting the scan's own DAC writes. In exchange the
// loop must pet the watchdog itself and poll for the abort character, since the command
// processor is not running either.
//
// Per point timing is deterministic because the USB write for point N-1 is overlapped with
// the physical settling of point N. This is the same pipelining idea already used by the
// host driven RFAACQ path, moved inside the firmware.
// =======================================================================================

QUADscanParms *QUADscanP[2] = {NULL,NULL};

// Allocated alongside the calibration table, for any present module. Called from QUADcalInit.
static void QUADscanParmsInit(int brd)
{
  if(QUADscanP[brd] == NULL) QUADscanP[brd] = new QUADscanParms;
  if(QUADscanP[brd] == NULL) return;
  QUADscanP[brd]->StartMZ    = 50;
  QUADscanP[brd]->StopMZ     = 500;
  QUADscanP[brd]->StepMZ     = 1;
  QUADscanP[brd]->Dwell      = 2;
  QUADscanP[brd]->NumScans   = 1;
  QUADscanP[brd]->TrigOutEna = false;
  QUADscanP[brd]->AcqEna     = true;
  QUADscanP[brd]->FrameOnNoAcq = true;
  strcpy(QUADscanP[brd]->StartPin, "NA");
  QUADscanP[brd]->AcqSrc     = QUADsrcADC;
  QUADscanP[brd]->ElectAdd   = 32;
  QUADscanP[brd]->ElectHW    = true;
  QUADscanP[brd]->ElectTmo   = 1000;
  QUADscanP[brd]->CountAdd   = 40;
}

// ---------------------------------------------------------------------------------------
// Electrometer acquisition source
//
// An IsolatedElectrometer in triggered burst mode (its mode 1) acquires a burst of samples on
// a rising edge on TRIGIN, or on the TWI software trigger, then publishes the burst sum and a
// completed-burst count. TWI_READ_TRIGDATA returns the count (24 bit) and the sum (32 bit) in
// one transaction, and the electrometer publishes the sum before it increments the count, so a
// changed count always comes with its matching sum. A point is therefore: trigger, then poll
// that one read until the count moves. The poll is used rather than a computed burst time
// because the burst time depends on the electrometer sample rate setting.
// The electrometer must already be configured (SMODE 1, SNUMP, SSRATE, SGAIN...) over TWI1CMD.
//
// STATUS AND BENCH TEST PLAN (build tested only, not yet run on hardware)
//   Needs the IsolatedElectrometer firmware that has TWI_READ_TRIGDATA (0x8B); an older build will
//   fail the preflight read. The electrometer TRIGIN is wired to LT (pin 13).
//    1. Electrometer: TWI1CMD,32,SMODE 1 then SNUMP, SSRATE as needed. Check GTWI reads TRIGST = 1.
//    2. SQSSRC,1,ELECT then QSCANSTAT,1 and check the electrometer lines.
//    3. Preflight failures, each must NAK before any header, and GERR must report the code:
//       electrometer unplugged or wrong SQSEADD (133), electrometer in mode 0 or 2 (133),
//       SPROTOG L profile active (135, DCBprofileLTattached).
//    4. Scope LT, quad RF and the electrometer. LT must pulse about 50uS after the dwell, never before
//       the quad has settled, and the electrometer burst must fall inside one point.
//    5. QSCAN a short range with SQSETRG HW, then TWI. Both must give the same point count and similar
//       sums. Electrometer GTRIGCNT must equal the point count and GTRIGMIS must stay 0.
//    6. Timeout: set SNUMP large and SQSETMO small, expect an aborted frame and error 134.
//    7. Abort with ESC mid scan, then run again.
//    8. Compare a peak against the MIPS ADC source at the same dwell.
//    9. Host driven: SQSEINIT,1 then RFAACQ points. First call returns 0, later calls return the previous
//       point's sum, -1 on a failure. RFAACQ without SQSEINIT NAKs.
//   10. LT is also the ethernet config line, which broke when it was flashed every 100mS (see the
//       1.236 note in RevisionHistory.md). Run the scan with the ethernet interface connected and
//       check the link stays up. If it drops, use SQSETRG TWI.
//   11. Wire1 speed: each point polls with a 9 byte transaction. At 100kHz that is about 1mS, at
//       400kHz (STWISPEED,1,400000) about 0.25mS.
// ---------------------------------------------------------------------------------------
#define ELECT_TWI_TRIGGER      0x0B   // Software trigger
#define ELECT_TWI_READ_MODE    0x83   // Operating mode, 1 = triggered burst
#define ELECT_TWI_READ_TRIGST  0x89   // Trigger state, 1 = armed
#define ELECT_TWI_READ_TRIGDAT 0x8B   // Count (24 bit) then burst sum (32 bit), little endian
#define ELECT_TRIGSTATE_ARMED  1
#define ELECT_READ_TRIES       3      // A transient NAK is retried before the point is failed
#define QUADelectTRIGPULSEuS   50     // LT trigger pulse width. Short, LT is also the ethernet config line

// Timing and error counters for the electrometer source, read with GQSESTAT. Reset by the preflight, so they
// cover the scan (QSCAN or an RFAACQ scan started with SQSEINIT) that follows. They exist to find where the
// time per point goes: the TWI reads, the burst, or failed reads that are retried (a failed read costs the
// I2C library timeout, which does not depend on the bus speed).
static uint32_t stPoints,stPolls,stRetries,stFails;
static uint32_t stTrigUs,stWaitUs,stCompleteUs,stReadUs,stReadMaxUs;
static uint32_t stTrigDoneUs;                 // micros() when the last trigger returned
// Totals over every point since the preflight, so one scan gives averages and not just the last point
static uint32_t stSumComplete,stMinComplete,stMaxComplete,stSumWait,stSumPolls,stMaxPolls,stMultiPoll;

static void electStatsReset(void)
{
  stPoints = stPolls = stRetries = stFails = 0;
  stTrigUs = stWaitUs = stCompleteUs = stReadUs = stReadMaxUs = 0;
  stTrigDoneUs = 0;
  stSumComplete = stSumWait = stSumPolls = stMaxPolls = stMultiPoll = stMaxComplete = 0;
  stMinComplete = 0xFFFFFFFF;
}

static bool electReadData(QUADscanParms *sp, int *count, int *sum)
{
  uint8_t  d[7];
  int      tries;
  uint32_t t0 = micros();

  for(tries = 0; tries < ELECT_READ_TRIES; tries++)
  {
    if(TWI1readCmd(sp->ElectAdd, ELECT_TWI_READ_TRIGDAT, d, 7)) break;
    stRetries++;                                           // A failed read, retried
  }
  stReadUs = micros() - t0;                                // Includes any retries
  if(stReadUs > stReadMaxUs) stReadMaxUs = stReadUs;
  if(tries == ELECT_READ_TRIES) { stFails++; return false; }
  *count = d[0] | (d[1] << 8) | (d[2] << 16);
  *sum   = (int32_t)((uint32_t)d[3] | ((uint32_t)d[4] << 8) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 24));
  return true;
}

// ---------------------------------------------------------------------------------------
// QUADcount pulse counter source (SQSSRC COUNT)
//
// QUADcount (Products/MIPS/RFquad/QuadCount, register map v1.0) is a pointer-register I2C slave: write the
// register address, then read; the pointer auto-increments. Each trigger while ARMED runs one
// gate of GATE_LEN clocks, then the count goes to LAST_RESULT and COMPLETED (24 bit) increments
// in the same clock. COMPLETED (0x09) through LAST_RESULT (0x13) are contiguous, so one 11 byte
// read returns both, and each counter is latched when its low byte is read. COMPLETED plays the
// part of the electrometer burst count in QUADelectWait. The trigger is the same as the
// electrometer: LT (pin 13) wired to the QUADcount trigger input through the AUX connector
// (QUADcount JP1 on 2-4, rising edge), or a CONTROL write with SOFT_TRIG for SQSETRG TWI.
// The host sets GATE_LEN, HOLDOFF and the threshold DAC before the scan, and SQSETMO longer
// than the gate.
#define QC_REG_ID             0x00
#define QC_DEVICE_ID          0xC1
#define QC_REG_CONTROL        0x02
#define QC_REG_GATELEN        0x04    // 32 bit, little endian, 10 nS clocks
#define QC_REG_COMPLETED      0x09    // COMPLETED 0x09-0x0B, MISSED 0x0C-0x0D, FIFO_LEVEL 0x0E-0x0F, LAST_RESULT 0x10-0x13
#define QC_READ_LEN           11
#define QC_CTL_ARM            0x01
#define QC_CTL_SOFTTRIG       0x02
#define QC_CTL_FIFORESET      0x08
#define QC_CTL_KEEP           0xD0    // Bits kept from the host setting: b4 trigger edge, b6 test pulses, b7 DAC park.
                                      // b5 (internal trigger) is cleared, it would run gates of its own

static uint8_t countCtl[2] = {QC_CTL_ARM, QC_CTL_ARM};   // CONTROL value that keeps the counter armed

static bool countWrite(uint8_t add, uint8_t reg, uint8_t val)
{
  Wire1.beginTransmission(add);
  Wire1.write(reg);
  Wire1.write(val);
  return (Wire1.endTransmission() == 0);
}

static bool countReadData(QUADscanParms *sp, int *completed, int *result)
{
  uint8_t  d[QC_READ_LEN];
  int      tries;
  uint32_t t0 = micros(), r;

  for(tries = 0; tries < ELECT_READ_TRIES; tries++)
  {
    if(TWI1readCmd(sp->CountAdd, QC_REG_COMPLETED, d, QC_READ_LEN)) break;
    stRetries++;                                           // A failed read, retried
  }
  stReadUs = micros() - t0;                                // Includes any retries
  if(stReadUs > stReadMaxUs) stReadMaxUs = stReadUs;
  if(tries == ELECT_READ_TRIES) { stFails++; return false; }
  *completed = d[0] | (d[1] << 8) | (d[2] << 16);
  r = (uint32_t)d[7] | ((uint32_t)d[8] << 8) | ((uint32_t)d[9] << 16) | ((uint32_t)d[10] << 24);
  if(r > 0x7FFFFFFF) r = 0x7FFFFFFF;                       // -1 means a failure to the host, never stream a negative count
  *result = (int)r;
  return true;
}

// Checks the QUADcount answers with its device ID and has a gate length set, then arms it with the
// internal trigger off and the FIFO cleared. Returns 0 or an ERR_ code.
static int QUADcountPreflight(int brd)
{
  QUADscanParms *sp = QUADscanP[brd];
  uint8_t        id = 0, ctl = 0, g[4];
  int            completed,result;

  if(!TWI1readCmd(sp->CountAdd, QC_REG_ID, &id, 1))      return ERR_QUADNOELECT;
  if(id != QC_DEVICE_ID)                                 return ERR_QUADNOELECT;
  // GATE_LEN reads 0 after a QUADcount power up (RTL v0.8); a zero gate would stream zeros
  if(!TWI1readCmd(sp->CountAdd, QC_REG_GATELEN, g, 4))   return ERR_QUADNOELECT;
  if((g[0] | g[1] | g[2] | g[3]) == 0)                   return ERR_QUADNOELECT;
  if(!TWI1readCmd(sp->CountAdd, QC_REG_CONTROL, &ctl, 1)) return ERR_QUADNOELECT;
  countCtl[brd] = (ctl & QC_CTL_KEEP) | QC_CTL_ARM;
  if(!countWrite(sp->CountAdd, QC_REG_CONTROL, countCtl[brd] | QC_CTL_FIFORESET)) return ERR_QUADNOELECT;
  if(!countReadData(sp, &completed, &result))            return ERR_QUADNOELECT;
  electLast[brd] = completed;
  return 0;
}

// Called before any frame header is emitted. Returns 0 or an ERR_ code.
int QUADelectPreflight(int brd)
{
  QUADscanParms *sp = QUADscanP[brd];
  static bool    wire1Started = false;
  uint8_t        mode = 0, state = 0;
  int            count,sum,err;

  if(sp->ElectHW && DCBprofileLTattached) return ERR_QUADLTBUSY;
  electStatsReset();
  if(!wire1Started) { Wire1.begin(); wire1Started = true; }
  Wire1.setClock(Wire1DefaultSpeed);
  if(sp->AcqSrc == QUADsrcCOUNT)
  {
    if((err = QUADcountPreflight(brd)) != 0) return err;
  }
  else
  {
    if(!TWI1readCmd(sp->ElectAdd, ELECT_TWI_READ_MODE, &mode, 1))   return ERR_QUADNOELECT;
    if(mode != 1)                                                    return ERR_QUADNOELECT;
    if(!TWI1readCmd(sp->ElectAdd, ELECT_TWI_READ_TRIGST, &state, 1)) return ERR_QUADNOELECT;
    if(state != ELECT_TRIGSTATE_ARMED)                               return ERR_QUADNOELECT;
    if(!electReadData(sp, &count, &sum))                             return ERR_QUADNOELECT;
    electLast[brd] = count;
  }
  if(sp->ElectHW)
  {
    // LT is the controller L LED and the ethernet config line, idle state is LOW. Drive it as an
    // output for the electrometer trigger and leave it LOW afterwards, as at power up.
    pinMode(LT, OUTPUT);
    digitalWrite(LT, LOW);
  }
  return 0;
}

// Start one electrometer acquisition. The electrometer ignores the trigger, and counts it as
// missed, if it is still busy with the previous burst, which shows up as a wait timeout.
bool QUADelectTrigger(int brd)
{
  QUADscanParms *sp = QUADscanP[brd];
  uint32_t       t0 = micros();
  bool           ok;

  if(sp->ElectHW)
  {
    digitalWrite(LT, HIGH);
    delayMicroseconds(QUADelectTRIGPULSEuS);
    digitalWrite(LT, LOW);
#if defined(TestMode) && SimElectrometer
    SimElectHWtrigger();                                 // Simulated electrometer, see TestSimElect.cpp
#endif
    ok = true;
  }
  else if(sp->AcqSrc == QUADsrcCOUNT) ok = countWrite(sp->CountAdd, QC_REG_CONTROL, countCtl[brd] | QC_CTL_SOFTTRIG);
  else ok = TWI1sendCmd(sp->ElectAdd, ELECT_TWI_TRIGGER);
  stTrigDoneUs = micros();
  stTrigUs     = stTrigDoneUs - t0;
  return ok;
}

// Wait for the triggered burst to complete and return its sum.
bool QUADelectWait(int brd, int *sum, int *err)
{
  QUADscanParms *sp = QUADscanP[brd];
  uint32_t       t0 = millis();
  uint32_t       u0 = micros();
  uint32_t       polls = 0;
  int            count;

  while(true)
  {
    polls++;
    bool ok = (sp->AcqSrc == QUADsrcCOUNT) ? countReadData(sp, &count, sum) : electReadData(sp, &count, sum);
    if(!ok) { *err = ERR_QUADNOELECT; return false; }
    if(count != electLast[brd])
    {
      electLast[brd] = count;
      stPolls      = polls;
      stWaitUs     = micros() - u0;                       // Time spent in this wait
      stCompleteUs = micros() - stTrigDoneUs;             // From the end of the trigger to the completion being seen
      stPoints++;
      stSumComplete += stCompleteUs;
      stSumWait     += stWaitUs;
      stSumPolls    += polls;
      if(stCompleteUs < stMinComplete) stMinComplete = stCompleteUs;
      if(stCompleteUs > stMaxComplete) stMaxComplete = stCompleteUs;
      if(polls > stMaxPolls) stMaxPolls = polls;
      if(polls > 1) stMultiPoll++;
      return true;
    }
    if((millis() - t0) > (uint32_t)sp->ElectTmo) { *err = ERR_QUADELECTTMO; return false; }
    WDT_Restart(WDT);
  }
}

// GQSESTAT: timing and error counters for the electrometer source since the last preflight (a QSCAN, or SQSEINIT).
// Reports points,trigUs,waitUs,completeUs,polls,readUs,readMaxUs,retries,fails. Times are for the last point, in
// microseconds. completeUs runs from the end of the trigger to the completion being seen, so it holds the burst, the
// electrometer's time to publish it, and for RFAACQ the host's turnaround. retries counts failed TWI reads that were
// retried, fails counts reads that failed all three tries.
void QUADscanGetElectStat(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  serial->print(stPoints);      serial->print(",");
  serial->print(stTrigUs);      serial->print(",");
  serial->print(stWaitUs);      serial->print(",");
  serial->print(stCompleteUs);  serial->print(",");
  serial->print(stPolls);       serial->print(",");
  serial->print(stReadUs);      serial->print(",");
  serial->print(stReadMaxUs);   serial->print(",");
  serial->print(stRetries);     serial->print(",");
  serial->println(stFails);
}

// GQSESUM: averages over every point since the last preflight. Reports points,avgCompleteUs,minCompleteUs,
// maxCompleteUs,avgWaitUs,avgPolls x100,maxPolls,pointsNeedingMoreThanOnePoll. In a QSCAN the completion time is the
// burst plus the electrometer's time to publish it plus the poll granularity, with no host in the loop, so the minimum
// and average are the electrometer's real latency. In an RFAACQ scan it also includes the host's turnaround between
// calls. avgPolls x100 is 100 when every wait found the burst already finished.
void QUADscanGetElectSummary(int Module)
{
  int b;
  if((b = QUADcalBoard(Module)) == -1) return;
  SendACKonly; if(SerialMute) return;
  uint32_t n = (stPoints > 0) ? stPoints : 1;
  serial->print(stPoints);                                   serial->print(",");
  serial->print(stSumComplete / n);                          serial->print(",");
  serial->print((stPoints > 0) ? stMinComplete : 0);         serial->print(",");
  serial->print(stMaxComplete);                              serial->print(",");
  serial->print(stSumWait / n);                              serial->print(",");
  serial->print((stSumPolls * 100) / n);                     serial->print(",");
  serial->print(stMaxPolls);                                 serial->print(",");
  serial->println(stMultiPoll);
}

// Host driven (RFAACQ) support. The host sends SQSEINIT once per scan, then each RFAACQ returns
// the previous point's sum, sets the next point, and triggers.
void QUADelectHostReset(int brd)
{
  electHostReady[brd]   = false;
  electHostPending[brd] = false;
}

bool QUADelectHostReady(int brd)
{
  return electHostReady[brd];
}

// Returns the previous point's sum, or 0 on the first call of a scan, or -1 on a failure (a sum
// is never negative, so -1 is unambiguous to the host).
int QUADelectHostPrev(int brd)
{
  int sum = 0,err;

  if(!electHostPending[brd]) return 0;
  electHostPending[brd] = false;
  if(!QUADelectWait(brd, &sum, &err)) { SetErrorCode(err); return -1; }
  return sum;
}

void QUADelectHostTrigger(int brd)
{
  if(QUADelectTrigger(brd)) electHostPending[brd] = true;
}

// Acquire one spectrum point. Returns false on ADC or electrometer timeout or failure; the
// caller aborts the scan rather than emitting a bad point.
static bool QUADscanAcquire(int b, int *sum)
{
  if(QUADsrcIsTWI(QUADscanP[b]->AcqSrc))
  {
    int err = 0;
    if(!QUADelectTrigger(b)) { SetErrorCode(ERR_QUADNOELECT); return false; }
    if(!QUADelectWait(b, sum, &err)) { SetErrorCode(err); return false; }
    return true;
  }
  if(!ADCrbTrigger()) return false;
#if defined(TestMode) && SimQUAD
  // Simulated module, see TestSim.cpp: the real ADC acquires (on an unconnected input) so the
  // timing is real, then the sum is replaced with the synthetic spectrum at this point
  if(!ADCfindSum(sum)) return false;
  *sum = SimQUADadcSum(b, ADCnumsamples);
  return true;
#else
  return ADCfindSum(sum);
#endif
}

static void QUADscanSendHeader(int numPoints, int scanNum, bool last)
{
  serial->write(0x55); serial->write(0x55); serial->write(0x55); serial->write(0x55);
  serial->write(QUADscanHDR);
  serial->write((byte)( numPoints        & 0xFF));
  serial->write((byte)((numPoints >>  8) & 0xFF));
  serial->write((byte)((numPoints >> 16) & 0xFF));
  serial->write((byte)( scanNum       & 0xFF));
  serial->write((byte)((scanNum >> 8) & 0xFF));
  serial->write(last ? 0xFF : 0x00);
}

static void QUADscanSendTrailer(bool aborted)
{
  serial->write(0xAE); serial->write(0xAE); serial->write(0xAE); serial->write(0xAE);
  serial->write(aborted ? QUADscanABORTED : QUADscanTRAILER);
}

// Fixed width, little endian. Fixed width matters: variable length ASCII would make the
// per point write time depend on the magnitude of the value, reintroducing exactly the
// timing jitter this feature exists to remove.
//
// The raw sum is sent rather than an average. Averaging ADCnumsamples samples buys
// resolution beyond the ADC's 12 bits; returning a 12 bit average would discard it. The
// host knows ADCnumsamples and can divide if it wants to.
static void QUADscanSendPoint(int sum)
{
  serial->write((byte)( (uint32_t)sum        & 0xFF));
  serial->write((byte)(((uint32_t)sum >>  8) & 0xFF));
  serial->write((byte)(((uint32_t)sum >> 16) & 0xFF));
  serial->write((byte)(((uint32_t)sum >> 24) & 0xFF));
}

// Poll for the abort character. The command processor is not running during a scan, so
// anything else that arrives is pushed into the normal input ring buffer to be handled
// after the scan. Discarding it, as an earlier version did, silently ate any command typed
// while a scan was running.
static bool QUADscanAbortRequested(void)
{
  bool abort = false;

  while(serial->available())
  {
    char c = serial->read();
    if(c == QUADscanABORTCHAR) abort = true;
    else PutCh(c);
  }
  return abort;
}

// Compute the point count for the current parameters, or -1 if they are not valid.
static int QUADscanPointCount(int b)
{
  QUADscanParms *sp = QUADscanP[b];
  float span;
  int   n;

  if(sp == NULL) return -1;
  if(sp->StepMZ == 0) return -1;
  span = sp->StopMZ - sp->StartMZ;
  if(span == 0) return 1;
  // The step must move from start towards stop
  if((span > 0) && (sp->StepMZ < 0)) return -1;
  if((span < 0) && (sp->StepMZ > 0)) return -1;
  n = (int)(span / sp->StepMZ) + 1;
  if(n < 1) return -1;
  return n;
}

// Fixed width, brief pulse on the user selected output channel, once at the start of every
// scan. "NA" (the default) disables it. Unlike TRGOUT this goes through SetOutput, a full
// SPI transaction (see Hardware.cpp), so it is deliberately only called once per scan and
// not once per point the way the SQSTRIG pulse is.
#define QUADscanSTARTPULSEuS   200

static void QUADscanStartPulse(QUADscanParms *sp)
{
  if(sp->StartPin[0] == 'N') return;   // "NA"
  SetOutput(sp->StartPin[0], HIGH);
  delayMicroseconds(QUADscanSTARTPULSEuS);
  SetOutput(sp->StartPin[0], LOW);
}

// Runs one scan's worth of points through the MIPS ADC, exactly as QUADscanGo always has.
// Returns false if the scan should be treated as aborted; the caller still sends a trailer
// either way, see the note on the priming acquisition below.
static bool QUADscanRunScanADC(int b, QUADscanParms *sp, int numPoints)
{
  float cmdMZ,delta;
  int   sum = 0;

  // Prime the pipeline: set the first point and acquire it before the loop, so that inside
  // the loop the USB write for the previous point overlaps this point's settling.
  QUADcalApply(b, sp->StartMZ, &cmdMZ, &delta);
  RFAsetScanPoint(b, cmdMZ, delta);
  if(sp->TrigOutEna) SetTRGOUT;
  if(sp->Dwell > 0) delay(sp->Dwell);
  // A failed priming acquisition must not skip the trailer. This used to break straight out
  // of the scan loop, past the trailer send in the caller, so an ADC timeout on the very
  // first point of a scan left the host holding a header, no points, and nothing to
  // terminate on: neither the promised byte count nor a trailer ever arrived and only a host
  // side idle timeout recovered it. The caller always sends a trailer regardless of what this
  // returns.
  if(!QUADscanAcquire(b, &sum)) return false;
  if(sp->TrigOutEna) ResetTRGOUT;
  for(int i = 1; i < numPoints; i++)
  {
    WDT_Restart(WDT);
    if(QUADscanAbortRequested()) return false;
    uint32_t t0 = micros();
    if(sp->TrigOutEna) SetTRGOUT;
    // Set this point, which starts the physical settling. The calibration table maps the
    // requested (true) m/z to the m/z that must be commanded, and supplies the resolving DC
    // offset for that mass. With the table disabled or empty this is a pass through: cmdMZ =
    // requested, delta = 0.
    QUADcalApply(b, sp->StartMZ + (float)i * sp->StepMZ, &cmdMZ, &delta);
    RFAsetScanPoint(b, cmdMZ, delta);
    // Stream the previous point while this one settles
    QUADscanSendPoint(sum);
    // Wait out whatever is left of the dwell
    while((micros() - t0) < (uint32_t)(sp->Dwell * 1000)) ;
    if(!QUADscanAcquire(b, &sum)) return false;
    if(sp->TrigOutEna) ResetTRGOUT;
  }
  QUADscanSendPoint(sum);      // The final point of this scan
  return true;
}

// Runs one scan's worth of points with no ADC involvement at all: just step through m/z on
// the dwell timer, driving whichever pulses are enabled, for an external DAQ system to
// capture against. No pipelining needed since there is no acquisition to overlap with.
static bool QUADscanRunScanNoADC(int b, QUADscanParms *sp, int numPoints)
{
  float cmdMZ,delta;

  for(int i = 0; i < numPoints; i++)
  {
    WDT_Restart(WDT);
    if(QUADscanAbortRequested()) return false;
    QUADcalApply(b, sp->StartMZ + (float)i * sp->StepMZ, &cmdMZ, &delta);
    RFAsetScanPoint(b, cmdMZ, delta);
    if(sp->TrigOutEna) SetTRGOUT;
    if(sp->Dwell > 0) delay(sp->Dwell);
    if(sp->TrigOutEna) ResetTRGOUT;
  }
  return true;
}

void QUADscanGo(int Module)
{
  int   b,numPoints,err;
  bool  aborted = false;
  QUADscanParms *sp;

  if((b = QUADcalBoard(Module)) == -1) return;
  sp = QUADscanP[b];
  if(sp == NULL) BADARG;
  // Validate everything before any frame header is emitted, so the host never sees a
  // truncated or headerless stream.
  // Distinct error codes so a failed QSCAN explains itself through GERR rather than
  // collapsing six different conditions into one BADARG.
  if(!RFAarray[b]->Enabled)       { SetErrorCode(ERR_QUADNOTENABLED);    SendNAK; return; }
  if(!MIPSconfigData.PowerEnable) { SetErrorCode(ERR_QUADPOWEROFF);      SendNAK; return; }
  // Rev 3 always passes; Rev 1/2 routes resolving DC through DCBchan and would otherwise
  // silently run the whole scan without ever moving it, see RFAresolvingDCReady.
  if(!RFAresolvingDCReady(b))     { SetErrorCode(ERR_QUADNODCBCHAN);     SendNAK; return; }
  if((numPoints = QUADscanPointCount(b)) == -1)
                                  { SetErrorCode(ERR_QUADBADRANGE);      SendNAK; return; }
  // Every point lies between start and stop, so checking both covers the whole scan
  if(!RFAmzInRange(b, sp->StartMZ) || !RFAmzInRange(b, sp->StopMZ))
                                  { SetErrorCode(ERR_QUADBADRANGE);      SendNAK; return; }
  if(numPoints > QUADscanMAXPOINTS)
                                  { SetErrorCode(ERR_QUADTOOMANYPOINTS); SendNAK; return; }
  if(!QUADcalRangeOK(b, sp->StartMZ, sp->StopMZ))
                                  { SetErrorCode(ERR_QUADOUTSIDECAL);    SendNAK; return; }
  if(sp->NumScans < 1)            { SetErrorCode(ERR_QUADBADRANGE);      SendNAK; return; }
  // Claim the ADC, unless this scan is stepping through m/z for an external DAQ system
  // instead of acquiring with the MIPS ADC. ADCvectors must cover every point of every scan:
  // ADC_Handler tears the ADC down and calls ReleaseADC once ADCvectorNum reaches it, so
  // leaving it at the default of 1 would dismantle the ADC after the very first spectrum
  // point.
  if(sp->AcqEna && QUADsrcIsTWI(sp->AcqSrc))
  {
    // Electrometer or QUADcount source: no MIPS ADC. Check it is there and armed before any header goes out.
    QUADelectHostReset(b);
    if((err = QUADelectPreflight(b)) != 0) { SetErrorCode(err); SendNAK; return; }
  }
  else if(sp->AcqEna)
  {
    ADCvectors = (numPoints * sp->NumScans) + 2;
    if((err = ADCrbSetup()) != 0)
    {
      SetErrorCode(err);
      SendNAK;
      return;
    }
  }
  SendACKonly;
  DisplayMessage("Scanning");
  // With the ADC disabled, FrameOnNoAcq decides whether the header/trailer framing still
  // runs with no point payload, for host bookkeeping, or nothing is streamed at all.
  bool sendFrame = sp->AcqEna || sp->FrameOnNoAcq;
  for(int scan = 0; (scan < sp->NumScans) && !aborted; scan++)
  {
    // No acquisition means no data values follow, so the header announces 0 points and a parser
    // that reads the announced count lands directly on the trailer
    if(sendFrame) QUADscanSendHeader(sp->AcqEna ? numPoints : 0, scan, (scan == (sp->NumScans - 1)));
    QUADscanStartPulse(sp);      // once per scan, before the first point moves
    if(sp->AcqEna) aborted = !QUADscanRunScanADC(b, sp, numPoints);
    else            aborted = !QUADscanRunScanNoADC(b, sp, numPoints);
    if(sendFrame) QUADscanSendTrailer(aborted);
  }
  if(sp->TrigOutEna) ResetTRGOUT;
  if(sp->AcqEna && (sp->AcqSrc == QUADsrcADC)) ADCstop();
  // Park back at the scan's start m/z rather than leaving the module sitting at whatever
  // point the scan happened to finish on. Besides being the sane idle state, this also
  // bounds the settling jump the next scan's priming step has to make: without it, that
  // jump is whatever gap is left between this scan's last point and the next scan's
  // StartMZ, which showed up as noise on the first point or two of the following scan.
  // Applies whether or not the ADC was used - the module still moved through m/z either way.
  {
    float cmdMZ,delta;
    QUADcalApply(b, sp->StartMZ, &cmdMZ, &delta);
    RFAsetScanPoint(b, cmdMZ, delta);
  }
  DismissMessage();
  // A strobe from the ADC m/z input (RFAmzInput) that came in while the scan blocked the threads must not be applied now
  RFAmzInputClear();
  // The scan moved m/z, the setpoint and the pole DACs. Let the loop resynchronise from
  // the module structure rather than leaving the hardware wherever the scan finished.
  RFAupdate = true;
}
