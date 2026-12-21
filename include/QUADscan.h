#ifndef QUADSCAN_H_
#define QUADSCAN_H_

#include "RFamp.h"
#include "Serial.h"

//
// QUADscan supports the firmware resident m/z scan for the RF QUAD module, and the mass
// calibration table that scan applies.
//
// Works on any revision. The calibration table and scan parameters are pure m/z arithmetic
// with no dependency on which DAC hardware actually drives the quad, and RFAsetScanPoint
// already dispatches to the right hardware path per module (see setRFADAC/SetResolvingDC
// in RFamp.cpp). The one Rev specific requirement is that a Rev 1/2 module needs its
// resolving DC bias channel (DCBchan, set with SRFADCCH) configured before QSCAN will run;
// see RFAresolvingDCReady. Rev 3 has no such requirement, its resolving DC DACs are on
// board. See the EEPROM note below for why the calibration table lives outside RFAdata.
//
// Mass calibration
// ----------------
// The table holds up to QUADcalMAX rows, each recording:
//    Actual    the true m/z
//    Measured  the m/z that had to be commanded to put the peak at Actual
//    Delta     the resolving DC offset that gave the best peak shape at that m/z
//
// Two independent piecewise linear interpolations are performed, both keyed on Actual:
//    Actual -> Measured   gives the m/z to command
//    Actual -> Delta      gives the resolving DC offset to apply
//
// Outside the calibrated range both are extrapolated from the slope of the first or last
// segment. A scan whose range falls more than QUADcalEXTRAP times the table span outside
// the table is rejected rather than silently extrapolated.
//

#define QUADcalMAX          10        // Maximum calibration table points
#define QUADcalEXTRAP       2.0       // Reject a scan beyond this multiple of the table span

// This structure is the in RAM working copy. It is deliberately NOT a member of RFAdata.
//
// RFAdata is exactly 352 bytes and is written to the module EEPROM at offset 0. Adding the
// calibration table to it would grow sizeof(RFAdata) for every module including Rev 1. A
// Rev 1 field unit running this firmware would then write the larger structure to its
// module EEPROM, and if that module were later moved into a system running older firmware,
// the unguarded memcpy in that firmware's RestoreRFAsettings would overflow. Bug B10 is
// fixed going forward but the firmware already deployed cannot be retrofitted. Keeping the
// table in a separate EEPROM region leaves sizeof(RFAdata) untouched.
typedef struct
{
  int8_t   NumPoints;                 // 0 to QUADcalMAX
  bool     Enabled;                   // Apply the table during a scan
  float    Actual[QUADcalMAX];        // True m/z
  float    Measured[QUADcalMAX];      // m/z that produced the peak at Actual
  float    Delta[QUADcalMAX];         // Resolving DC offset, volts
  float    ResScale;                  // Measured correction to the theoretical resolution
                                      // sensitivity. Default 1.0
} QUADcal;

// Resolution scaling
// ------------------
// QUADupdate sets the resolving DC to the apex value for mass (m - Res). Near the apex of the
// stability diagram the base peak width is about m/dm = 0.126 / (0.16784 - U/V) (Dawson), so
// one amu of Res changes the peak width by 1/(0.126*K) amu, 1.332 amu at the theoretical
// K = 1/0.16784 = 5.958 and 1.443 amu at K = 5.5. To make one amu of Res give one amu of
// peak width the Res used in the calculation is
//    Res_eff = Res / S,   S = ResScale / (QUADresWIDTH * K)
// so Res is the peak width in amu from the model, before the table deltas. The scaling is the
// same whether or not the table is in use, so the host RFAACQ scan, QSCAN and calibration all
// apply the same DC. ResScale corrects for what the theory does not include (fringing fields,
// ion energy, FWHM against base width), measure it on the system. The host UI keeps it in its
// method file and sends it with SQCRSF; SQCNUM 0 does not reset it.
#define QUADresWIDTH          0.126     // Dawson's apex resolution constant
#define QUADkTHEORY           5.958257713248639   // 1/0.16784, V0-p/U at the apex
#define QUADresSCALEdefault   1.0
#define QUADresSCALEmin       0.1
#define QUADresSCALEmax       10.0

// On EEPROM representation. The fields are flattened rather than nesting QUADcal so there
// is only one round of alignment padding. Version 2 is 144 bytes (version 1, without
// Reserved and ResScale, was 136 and is still accepted by QUADcalLoad).
//
// Module EEPROM is an AT24CS04, 512 bytes total. RFAdata occupies 0..351.
//
// THE OFFSET MUST BE A MULTIPLE OF 16. The AT24C04 has a 16 byte page, and a page write
// that starts part way into a page wraps around to the start of that page instead of
// continuing into the next one. WriteEEPROM in Hardware.cpp writes in fixed 16 byte
// chunks from the supplied address, so an unaligned offset silently scrambles the record.
// The write still ACKs and returns success; the corruption only shows up as a CRC failure
// on the next read. This cost a debugging session, hence the static_assert below.
//
// 368 leaves 16 bytes of growth room for RFAdata (352). The version 2 record ends exactly at
// the end of the device: 368 + 144 = 512. Chunks land at 368, 384 ... 496, all page aligned.
//
// Version 2 uses 368..511, the whole of the remaining space; there is no room left to grow
// the record.
//
// 368..511 also sits entirely within the upper 256 byte half, so the record never crosses
// the boundary that ReadEEPROM/WriteEEPROM handle via the device address bit.
#define QUADcalEEPROMOFFSET 368
#define QUADcalSIG          0x51434C31UL    // "QCL1"
#define QUADcalVERSION      2
#define QUADcalVERSION1     1
#define QUADcalEEPROMSIZE   512

typedef struct
{
  uint32_t Signature;                 // QUADcalSIG
  int16_t  Size;                      // sizeof(QUADcalRecord)
  int8_t   Version;                   // QUADcalVERSION
  int8_t   NumPoints;
  bool     Enabled;
  float    Actual[QUADcalMAX];
  float    Measured[QUADcalMAX];
  float    Delta[QUADcalMAX];
  float    Reserved;                  // Was the resolution pivot (ResCal), removed. Written 0, ignored
  float    ResScale;
  uint16_t CRC;                       // CRC16 over everything above
} QUADcalRecord;

// Version 1 record, read only, so a table saved by older firmware still loads
typedef struct
{
  uint32_t Signature;
  int16_t  Size;
  int8_t   Version;
  int8_t   NumPoints;
  bool     Enabled;
  float    Actual[QUADcalMAX];
  float    Measured[QUADcalMAX];
  float    Delta[QUADcalMAX];
  uint16_t CRC;
} QUADcalRecordV1;

// Allocated at init time for any present RF QUAD module; NULL otherwise. See QUADcalInit.
// Scan parameters. RAM only, not persisted: the version 2 calibration record uses all of the
// EEPROM region (368..511) and these need 24 bytes, so persisting them would require
// relocating or shrinking the calibration record. Defaults are applied at init.
typedef struct
{
  float StartMZ;
  float StopMZ;
  float StepMZ;
  int   Dwell;                 // Settle time per point, mS
  int   NumScans;              // Scans per QSCAN command
  bool  TrigOutEna;            // Drive TRGOUT during the scan for timing verification
  char  StartPin[3];           // Output pulsed once at the start of every scan, 'A' thru
                                // 'P'. "NA" disables it (the default). For an external DAQ
                                // system that needs a sync edge per spectrum, not per point.
  bool  AcqEna;                 // Use the MIPS ADC to acquire and stream each point.
                                // Default TRUE, the original behavior. FALSE steps through
                                // m/z on the dwell timer only and never touches the ADC, for
                                // a scan driven entirely by an external DAQ system synced
                                // off StartPin / TrigOutEna. See FrameOnNoAcq for what, if
                                // anything, still gets streamed in that case.
  bool  FrameOnNoAcq;           // Only meaningful when AcqEna is FALSE. TRUE (default)
                                // still streams the header/trailer per scan, with no point
                                // payload, so the host retains scan start/end bookkeeping.
                                // FALSE streams nothing at all during the scan.
  uint8_t AcqSrc;               // Acquisition source when AcqEna is TRUE. QUADsrcADC (default) uses the
                                // MIPS ADC. QUADsrcELECT triggers an IsolatedElectrometer in triggered
                                // burst mode (mode 1) and reads the burst sum over TWI1. The streamed
                                // point is the electrometer burst sum, 4 bytes, same framing.
                                // QUADsrcCOUNT triggers a QUADcount pulse counter on TWI1 and streams
                                // its gate count (LAST_RESULT). The ELECT trigger, timeout and host
                                // driven (SQSEINIT/RFAACQ) settings apply to COUNT as well.
  uint8_t ElectAdd;             // Electrometer TWI1 address, decimal. Default 32 (0x20)
  bool    ElectHW;              // TRUE (default) triggers by pulsing LT (pin 13), wired to the electrometer
                                // TRIGIN. FALSE sends the electrometer TWI software trigger instead.
  int     ElectTmo;             // Max mS to wait for the electrometer to finish one point. Default 1000
                                // (also the QUADcount gate timeout, must exceed its gate length)
  uint8_t CountAdd;             // QUADcount TWI1 address, decimal. Default 40 (0x28)
} QUADscanParms;

#define QUADscanMAXPOINTS   2000

#define QUADsrcADC          0         // Acquire with the MIPS ADC
#define QUADsrcELECT        1         // Acquire with an IsolatedElectrometer on TWI1
#define QUADsrcCOUNT        2         // Acquire with a QUADcount pulse counter on TWI1
// TRUE for the sources read over TWI1 (electrometer or QUADcount), which share the trigger,
// timeout, preflight and host driven RFAACQ code
#define QUADsrcIsTWI(src)   (((src) == QUADsrcELECT) || ((src) == QUADsrcCOUNT))

// Streaming frame markers. Same convention as ADCtrigger in ADCdrv.cpp so the host parser
// pattern is familiar.
#define QUADscanHDR         0xAA
#define QUADscanTRAILER     0xEA      // Normal completion
#define QUADscanABORTED     0xEB      // Scan was aborted
#define QUADscanABORTCHAR   0x1B      // ESC on the serial port aborts a running scan

extern QUADcal *QUADcalTable[2];
extern QUADscanParms *QUADscanP[2];
extern CommandList QUADscanCmdList;

// Electrometer acquisition source, shared by the QSCAN engine and the host driven RFAACQ path.
// QUADelectPreflight checks the electrometer ACKs, is in mode 1 and is armed, takes over LT if the
// hardware trigger is selected, and returns 0 or an ERR_ code. QUADelectTrigger starts one
// acquisition. QUADelectWait blocks until that acquisition completes, then returns its sum.
// QUADelectWait returns false on a TWI error or timeout, with the error code in *err.
int  QUADelectPreflight(int brd);
bool QUADelectTrigger(int brd);
bool QUADelectWait(int brd, int *sum, int *err);

// Host driven (RFAACQ) electrometer support. SQSEINIT calls the preflight and marks the scan ready;
// each RFAACQ then reads the previous point (QUADelectHostPrev, 0 on the first call, -1 on a
// failure), sets the next point, and triggers (QUADelectHostTrigger).
void QUADelectHostReset(int brd);
bool QUADelectHostReady(int brd);
int  QUADelectHostPrev(int brd);
void QUADelectHostTrigger(int brd);

// Prototypes

// Called from RFA_init for each board. Zeros the working copy and loads the EEPROM record
// if a valid record is present.
void QUADcalInit(int brd);

// Apply the calibration table. Returns the m/z to command and the resolving DC offset.
// With the table disabled or empty, commanded = actual and delta = 0.
void QUADcalApply(int brd, float actual, float *commanded, float *delta);

// Resolution scaling, see the Resolution scaling note above. QUADresSensitivity returns S, amu
// of peak width per amu of Res; QUADresEffective returns the Res QUADupdate should use.
float QUADresSensitivity(int brd);
float QUADresEffective(int brd, float res);

// True if the requested scan range is close enough to the calibrated range to be trusted.
bool QUADcalRangeOK(int brd, float startMZ, float stopMZ);

// Host interface
void QUADcalSetEnable(char *Module, char *value);
void QUADcalGetEnable(int Module);
void QUADcalSetNum(int Module, int num);
void QUADcalGetNum(int Module);
void QUADcalSetPoint(void);
void QUADcalGetPoint(int Module, int index);
void QUADcalReport(int Module);
void QUADcalSave(int Module);
void QUADcalRestore(int Module);
void QUADcalSetResScale(char *Module, char *value);
void QUADcalGetResScale(int Module);
void QUADcalGetResApplied(int Module);

// Scan engine
void QUADscanSetStart(char *Module, char *value);
void QUADscanGetStart(int Module);
void QUADscanSetStop(char *Module, char *value);
void QUADscanGetStop(int Module);
void QUADscanSetStep(char *Module, char *value);
void QUADscanGetStep(int Module);
void QUADscanSetDwell(int Module, int value);
void QUADscanGetDwell(int Module);
void QUADscanSetNumScans(int Module, int value);
void QUADscanGetNumScans(int Module);
void QUADscanSetTrig(char *Module, char *value);
void QUADscanGetTrig(int Module);
void QUADscanSetStartPin(char *Module, char *value);
void QUADscanGetStartPin(int Module);
void QUADscanSetAcqEna(char *Module, char *value);
void QUADscanGetAcqEna(int Module);
void QUADscanSetFrame(char *Module, char *value);
void QUADscanGetFrame(int Module);
void QUADscanSetSrc(char *Module, char *value);
void QUADscanGetSrc(int Module);
void QUADscanSetElectAdd(int Module, int value);
void QUADscanGetElectAdd(int Module);
void QUADscanSetCountAdd(int Module, int value);
void QUADscanGetCountAdd(int Module);
void QUADscanSetElectTrig(char *Module, char *value);
void QUADscanGetElectTrig(int Module);
void QUADscanSetElectTmo(int Module, int value);
void QUADscanGetElectTmo(int Module);
void QUADscanElectInit(int Module);
void QUADscanGetElectStat(int Module);
void QUADscanGetElectSummary(int Module);
void QUADscanStatus(int Module);
void QUADscanGo(int Module);

#endif
