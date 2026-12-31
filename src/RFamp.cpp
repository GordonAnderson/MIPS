//
// RFamp
//
//  This file provides the drivers used for the RF linear amplifier module designed to drive the 40 watt RF amplifier.
//  This module has 2 DC DAC outputs to be used to Quad DC bias with the addition of amplifiers.
//
// Updates for rev 3.0 module: (April 2026)
//   This module uses 18bit DACs for setting the drive level and the RF level setpoint. The CPLD logic was updated
//   to generate the needed chip selects to support the SPI 18bit DACs. The 3.0 modules also supports the QUAD resolving
//   DC module. The DC module also uses 18bit DACs using chip slects from the rev 3.0 quad module. This driver support
//   the DC module as well as the quad module.
//   Set the .Rev value to 3 to signal this 3.0 system is in use.
//   All commands moved from Serial.ccp to this module and registered during init.
//   Remaining updates needed:
//    - Perform initial setup via command, done
//    - Write calibration function for pole voltages and readbacks, done
//    - Write calibration function for pole HV supplies readbacks, done
//    - Add commands to read readbacks
//    - Note! power on controls the HV supplies
//
//  Some facts reguarding Q voltages
//  - DC is a fixed ratio of RF voltage, 11.916 times less that Vp-p for max res
//  - The voltage delta per AMU is fixed over the m/z range
//  - The DC voltage delta per AMU is fixed over the m/z range
//  - RF Vo-p = 0.000000072226*Freq*Freq*MZ*(Ro/1000)^2
//  - RF Vp-p = 2 * Vo-p
//  - DC V = =0.000000012122*Freq*Freq*MZ*(Ro/1000)^2
//  - DC pos on one set of poles, neg on the other
//
// Features:
//  - RF reference source
//  - Level readback and display
//  - Closed loop control
//      - 2 modes, open loop and closed loop
//  - RF amplifier monitoring
//      - DC voltage in
//      - DC current in
//      - Temp
//      - RF current
//      - RF voltage
//      - VSWR
//  - This module calculates and displays
//      - RF amp power in
//      - RF amp power out
//      - RF amp reflected power
//
// To do, Jan 9, 2022
//    1.) Add command and function to turn off/on resolving DC (done)
//        - One global flag for all QUADs in system
//    2.) Add auto range enable function (done)
//        - Add flag to data structure
//        - Set to high range when open loop mode is selected
//        - Switch range based on Setpoint in closed loop mode, only
//          check on change.
//    3.) Gain compensation with frequency change
//        - Use one parameter that is a gain multiplier, add to data structure
//        - Also save calibration frequency
//        - Correct is (1 - (cal freq - actual freq)) * correction factor. Freq in MHz
//        - High and low gain detectors
//        - High and low gain setpoints
//    4.) Add scanning function. Scan m/z and store data in internal buffer. Read data from selected
//        ADC port.
//        - Commands for the following:
//          - Start m/z
//          - Stop m/z
//          - Scan rate, m/z per sec
//          - Number of samples
//          - ADC channel for detector
//          - Average mode
//          - Trigger, external
//          - Start command
//          - Abort
//          - Command to read data
//          - Satus command
//    5.) Add mass calibration procedure, currently have voltage level calibration. This function
//        will support accurate scanning of m/z range

//
#include <Arduino.h>
#include "RFamp.h"
#include "QUADscan.h"
#include "RFAmzInput.h"
#include "Variants.h"
#include "Hardware.h"
#include "Table.h"
#include "Errors.h"

#include "AtomicBlock.h"
#include "DCbias.h"
#include "ADCdrv.h"
#include "TestSim.h"

#define Filter 0.05

extern Menu MainMenu;
extern bool NormalStartup;
extern ThreadController control;
extern int  SelectedDCBoard;
extern DCbiasData dcbd;
int GetDCbiasBoard(int chan, bool Response = true);

// Forward declarations for functions used in static initializers
void SetupRFAentries(void);
void RFAmoduleSelected(void);
static void RFAmzLimitsToUI(void);
void LowRangeCalPrep(void);
void HighRangeCalPrep(void);
void StartAutoTune(void);
void SaveRFAsettings(void);
void RestoreRFAsettings(void);
void RestoreRFAsettings(bool NoDisplay);
void SetUpdateFlag(void);
void UpdateLowRangeMenu(void);
void RFA_loop(void);
static void RFArev3Readbacks(int brd);
#ifdef TestMode
static void RFAsimMonitor(int brd);
static int  RFAsimSum = 0;    // RFAACQ, the synthetic sum latched at the trigger
#endif
void AddMainMenuEntry(MenuEntry *me);
// Calibration read functions (defined later in RFamp.cpp)
void RFdrvCalPrep(void);
void RFpP1readLR(void);
void RFpP2readLR(void);
void RFnP1readLR(void);
void RFnP2readLR(void);
void RFspP1readLR(void);
void RFspP2readLR(void);
void RFpP1read(void);
void RFpP2read(void);
void RFnP1read(void);
void RFnP2read(void);
void RFspP1read(void);
void RFspP2read(void);
void RFampCalibrate(void);
void SendFRAcpldCommand(int8_t addr, int16_t cmd);

//MIPS Threads
Thread RFAthread  = Thread();

#define RFAD    RFAarray[SelectedRFAboard]
#define DDSref  20000000

int      NumberOfRFAchannels = 0;
int      SelectedRFAboard=0;                                    // Active board, 0 or 1. This is also the index into the data array for RF amp
int      RFAmodule = 1;                                         // Selected RFamp module
bool     RFAupdate = true;                                      // Force all values to update
bool     QUADupdateFlag = false;                                // This is a flag set by the UI to cause the QUAD parameters to be recalculated
bool     ResolvingDCenable = true;                              // Allows disabling resolving DC but keep bias on.
uint16_t RFACPLDimage[2] = {(1<<RFAcpldSTATUS) | (1<<RFAcpldRANGE),(1<<RFAcpldSTATUS) | (1<<RFAcpldRANGE)}; // CPLD control word image

float    RFAmzMin[2] = {RFAmzMINdefault, RFAmzMINdefault};   // m/z limits, RAM only, see RFamp.h
float    RFAmzMax[2] = {RFAmzMAXdefault, RFAmzMAXdefault};

RFAdata  *RFAarray[2] = {NULL,NULL};       // Pointer to RF amp data arrays, one for each module. Allocated at init time
RFAdata  rfad;                             // Copy of the selected channels data, must be static used in menu structs

RFAstate *RFAstates[2] = {NULL,NULL};

// Auto tune parameters
#define QUAD_AT_MAX_DWN  5
bool quadTuneRequest = false;
bool quadTuning      = false;
bool quadTuneReport  = false;
bool quadATuseSWR    = true;
int  quadTuneBrd     = 0;
int  quadAThighP     = 25;
int  quadATmaxStep   = 20000;
int  quadATminF      = 400000;
int  quadATmaxF      = 1500000;
// Loop passes to wait after each frequency step before reading the RF level. The loop
// runs at 10Hz so this is in units of 100mS.
//
// This used to be hard coded to 20 (2 seconds). That was not an RF settling
// requirement, it was waiting out the level readback IIR filter (Filter = 0.05 at
// 10Hz, time constant about 2 seconds). quadAutoTune presets RFVPpp/RFVNpp to -1,
// which makes the readback code take the next sample unfiltered, so the filter does
// not have to be waited out at all. Real tank settling is Q/(pi*f), microseconds.
//
// Lower values allow proportionally finer frequency steps for the same total tune
// time, which is what a high Q tank needs; see the note at quadAutoTune().
int  quadATstepDelay = 5;
// Delay before the sweep starts, and after the drive level is changed, in 100mS units.
// This one is NOT a filter artifact: it has to cover the RF level actually decaying.
// If the module was already tuned and driving a high output, the level at the start
// frequency reads high for a while after the frequency jumps off resonance. Max is set
// from that stale reading, nothing later beats it, and the tune converges on the start
// frequency. 4 seconds; increase if a tune started from a high output state still fails.
int  quadATstartDelay = 40;
// Per step delay for the fine passes (TuneStep <= 500). The fine sweeps resolve small
// level differences, so they get more settling time than the coarse sweep.
int  quadATfineDelay = 10;
// Fraction of RangeThreshold at which the level detector range switches back down.
// SelectRange was a bare comparison against RangeThreshold, so a setpoint sitting near
// the threshold switched range on every pass of the 10Hz loop. Each switch changes both
// the readback calibration and the setpoint DAC calibration, so the chatter was visible
// in the reported level and, in closed loop, in the actual output.
//
// Switching up happens at RangeThreshold and back down at RFArangeHyst * RangeThreshold,
// so the setpoint has to move by (1 - RFArangeHyst) of the threshold to reverse a switch.
// System wide rather than per module, matching the auto tune parameters, and like them it
// is not saved: it returns to the value below after a reset.
float RFArangeHyst = 0.90;
// Board whose detector range is held by an active calibration page, -1 for none.
//
// The calibration pages select the range explicitly: LowRangeCalPrep sets low,
// HighRangeCalPrep sets high. Nothing held it there. RFdrvCalPrep zeroes SetPoint at the
// start of every calibration point, so in closed loop the 10Hz loop immediately called
// SelectRange(brd, 0) and dropped the hardware back to low range. The readback
// calibration never saw this because it is done in open loop, where SelectRange returns
// early on Mode, but the setpoint DAC calibration has to be done closed loop, where it
// does not. The high range setpoint DAC was therefore being calibrated with the range
// line low, so setRFADAC was writing through DACchansLR the whole time.
int RFArangeHoldBrd = -1;
enum quadATstate
{
  QUAD_AT_IDLE,
  QUAD_AT_UP,
  QUAD_AT_UP_SWR,
  QUAD_AT_DWN,
  QUAD_AT_DWN_SWR,
};

extern DialogBoxEntry RFAdialogEntriesPage2[];
extern DialogBoxEntry RFAdialogEntriesPage3[];
extern DialogBoxEntry RFAdialogEntriesCal[];
extern DialogBoxEntry RFAdialogEntriesQUAD[];
extern DialogBoxEntry RFAdialogEntriesCal2[];

DialogBoxEntry RFAdialogEntryDrive    = {"Drive         "     , 1, 4, D_FLOAT    , 0, 100, 0.1, 17, false, "%5.1f", &rfad.Drive, NULL, NULL};
DialogBoxEntry RFAdialogEntrySetPoint = {"SetPoint, Vp-p"     , 1, 4, D_FLOAT    , 0, 4000,  1, 17, false, "%5.0f", &rfad.SetPoint, NULL, NULL};

DialogBoxEntry RFAdialogEntriesPage1[] = {
  {"Module"             , 1, 0, D_INT      , 1, 1, 1, 20, false, "%2d", &RFAmodule, NULL, RFAmoduleSelected},
  {"Enable"             , 1, 1, D_ONOFF    , 0, 1, 1, 19, false, NULL, &rfad.Enabled, NULL, NULL},
  {"Mode"               , 1, 2, D_OPENCLOSE, 0, 1, 1, 17, false, NULL, &rfad.Mode, NULL, NULL},
  {"Frequency"          , 1, 3, D_INT      , 100000, 5000000, 1000, 15, false, "%7d", &rfad.Freq, NULL, NULL},
  RFAdialogEntryDrive,
  {"RF+ Vp-p"           , 1, 5, D_FLOAT    , 0, 0, 0, 17, true, "%5.0f", NULL, NULL, NULL},
  {"RF- Vp-p"           , 1, 6, D_FLOAT    , 0, 0, 0, 17, true, "%5.0f", NULL, NULL, NULL},
  {"RF power,W"         , 1, 7, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"SWR"                , 1, 8, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"Next page"          , 1, 9, D_PAGE     , 0, 0, 0, 0 , false, NULL, RFAdialogEntriesPage2, NULL, NULL},
  {"Return to main menu", 1, 10,D_MENU     , 0, 0, 0, 0 , false, NULL, &MainMenu, NULL, NULL},
  {NULL},
};

DialogBoxEntry RFAdialogEntriesPage2[] = {
  {"QUAD parameters"    , 1, 1, D_PAGE, 0, 0, 0, 0, false, NULL, RFAdialogEntriesQUAD, NULL, NULL},
  {"RF amp parameters"  , 1, 2, D_PAGE, 0, 0, 0, 0, false, NULL, RFAdialogEntriesPage3, NULL, NULL},
  {"Normal"             , 1, 3, D_YESNO, 0, 1, 1, 19, false, NULL, &rfad.Invert, NULL, NULL},
  {"Calibration"        , 1, 4, D_PAGE, 0, 0, 0, 0, false, NULL, RFAdialogEntriesCal, LowRangeCalPrep, NULL},
  {"Auto tune"          , 1, 5, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, StartAutoTune, NULL},
  {"Save settings"      , 1, 8, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, SaveRFAsettings, NULL},
  {"Restore settings"   , 1, 9, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, RestoreRFAsettings, NULL},
  {"First page"         , 1,10, D_PAGE, 0, 0, 0, 0, false, NULL, RFAdialogEntriesPage1, NULL, NULL},
  {NULL},
};

DialogBoxEntry RFAdialogEntriesQUAD[] = {
  {"Ro, mm"             , 1, 1, D_FLOAT    , 1, 10, 0.001, 17, false, "%5.3f", &rfad.Ro, NULL, NULL},
  {"RDC=RFpp/k, k="     , 1, 2, D_FLOAT    , 1, 10, 0.001, 17, false, "%5.3f", &rfad.K, NULL, NULL},
  {"ResolvingDC, V"     , 1, 3, D_FLOAT    , -400, 400, 0.1, 17, false, "%5.1f", &rfad.ResolvingDC, NULL, NULL},
  {"Pole Bias, V"       , 1, 4, D_FLOAT    , -400, 400, 1, 17, false, "%5.0f", &rfad.PoleBias, NULL, NULL},
  {"Resolution, AMU"    , 1, 5, D_FLOAT    , 0, 100, 1, 19, false, "%3.0f", &rfad.Res, NULL, NULL},
  {"m/z"                , 1, 6, D_FLOAT    , 10, 40000, 1, 17, false, "%5.0f", &rfad.mz, NULL, NULL},
  {"Update"             , 1, 7, D_FUNCTION , 0, 0, 0, 0, false, NULL, NULL, SetUpdateFlag, NULL},
  {"Previous page"      , 1,10, D_PAGE     , 0, 0, 0, 0, false, NULL, RFAdialogEntriesPage2, NULL, NULL},
  {NULL},
};

// Order need to remain constant
DialogBoxEntry RFAdialogEntriesPage3[] = {
  {"DC voltage, V"      , 1, 1, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"DC current, A"      , 1, 2, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"DC pwr in, W"       , 1, 3, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"Heatsink temp, C"   , 1, 4, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"RF voltage, Vrms"   , 1, 5, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"RF current, Irms"   , 1, 6, D_FLOAT    , 0, 0, 0, 17, true, "%5.2f", NULL, NULL, NULL},
  {"RF fwd pwr,W"       , 1, 7, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"RF rev pwr,W"       , 1, 8, D_FLOAT    , 0, 0, 0, 17, true, "%5.1f", NULL, NULL, NULL},
  {"SWR"                , 1, 9, D_FLOAT    , 0, 0, 0, 17, true, "%5.0f", NULL, NULL, NULL},
  {"Previous page"      , 1,10, D_PAGE     , 0, 0, 0, 0, false, NULL, RFAdialogEntriesPage2, NULL, NULL},
  {NULL},
};

// ADC raw values for calibration function
int VpP1adc,VpP2adc,VnP1adc,VnP2adc;
int VpP1adcLR,VpP2adcLR,VnP1adcLR,VnP2adcLR;
// Setpoint calibration values for calibration function
float SP1,SP2, SP1V, SP2V;
float SP1LR,SP2LR, SP1VLR, SP2VLR;

char RFcalP1[10];
char RFcalP2[10];

DialogBoxEntry RFAdialogEntriesCal[] = {
  {"Range thres"        , 1, 1, D_FLOAT , 0, 500, 1, 17, false, "%5.0f", &rfad.RangeThreshold, NULL, UpdateLowRangeMenu},
  {"Cal LR V+"          , 1, 2, D_TITLE , 0, 0, 0, 0, false, NULL, NULL, NULL, NULL},
  {RFcalP1              , 1, 3, D_FLOAT , 0, 100, 0.01, 17, false, "%5.2f", &rfad.Drive, RFdrvCalPrep, RFpP1readLR},
  {RFcalP2              , 1, 4, D_FLOAT , 0, 100, 0.01, 17, false, "%5.2f", &rfad.Drive, RFdrvCalPrep, RFpP2readLR},
  {"Cal LR V-"          , 1, 5, D_TITLE , 0, 0, 0, 0, false, NULL, NULL, NULL, NULL},
  {RFcalP1              , 1, 6, D_FLOAT , 0, 100, 0.01, 17, false, "%5.2f", &rfad.Drive, RFdrvCalPrep, RFnP1readLR},
  {RFcalP2              , 1, 7, D_FLOAT , 0, 100, 0.01, 17, false, "%5.2f", &rfad.Drive, RFdrvCalPrep, RFnP2readLR},
  {"Cal LR SP"          , 1, 8, D_TITLE , 0, 0, 0, 0, false, NULL, NULL, NULL, NULL},
  {" Point 1"           , 1, 9, D_FLOAT , 0, 4000, 1, 17, false, "%5.0f", &rfad.SetPoint, RFdrvCalPrep, RFspP1readLR},
  {" Point 2"           , 1,10, D_FLOAT , 0, 4000, 1, 17, false, "%5.0f", &rfad.SetPoint, RFdrvCalPrep, RFspP2readLR},
  {"Next"               , 1,11, D_PAGE  , 0, 0, 0, 0, false, NULL, RFAdialogEntriesCal2, HighRangeCalPrep, NULL},
  {NULL},
};

DialogBoxEntry RFAdialogEntriesCal2[] = {
  {"Calibrate V+"       , 1, 1, D_TITLE , 0, 0, 0, 0, false, NULL, NULL, NULL, NULL},
  {RFcalP1              , 1, 2, D_FLOAT , 0, 100, 0.1, 17, false, "%5.1f", &rfad.Drive, RFdrvCalPrep, RFpP1read},
  {RFcalP2              , 1, 3, D_FLOAT , 0, 100, 0.1, 17, false, "%5.1f", &rfad.Drive, RFdrvCalPrep, RFpP2read},
  {"Calibrate V-"       , 1, 4, D_TITLE , 0, 0, 0, 0, false, NULL, NULL, NULL, NULL},
  {RFcalP1              , 1, 5, D_FLOAT , 0, 100, 0.1, 17, false, "%5.1f", &rfad.Drive, RFdrvCalPrep, RFnP1read},
  {RFcalP2              , 1, 6, D_FLOAT , 0, 100, 0.1, 17, false, "%5.1f", &rfad.Drive, RFdrvCalPrep, RFnP2read},
  {"Calibrate SP"       , 1, 7, D_TITLE , 0, 0, 0, 0, false, NULL, NULL, NULL, NULL},
  {" Point 1"           , 1, 8, D_FLOAT , 0, 4000, 1, 17, false, "%5.0f", &rfad.SetPoint, RFdrvCalPrep, RFspP1read},
  {" Point 2"           , 1, 9, D_FLOAT , 0, 4000, 1, 17, false, "%5.0f", &rfad.SetPoint, RFdrvCalPrep, RFspP2read},
  {"Calibrate"          , 1,10, D_PAGE  , 0, 0, 0, 0, false, NULL, RFAdialogEntriesPage2, RFampCalibrate, NULL},
  {"Abort"              , 1,11, D_PAGE  , 0, 0, 0, 0, false, NULL, RFAdialogEntriesPage2, NULL, NULL},
  {NULL},
};

DialogBox RFAdialog = {
  {
    "RF amp parameters",
    ILI9340_BLACK,ILI9340_WHITE,2,0, 0,300, 220,B_DOUBLE,12
  },
  M_SCROLLING,0,0,false,RFAdialogEntriesPage1
};

MenuEntry MERFAmonitor = {" RF amp module", M_DIALOG,0,0,0,NULL,&RFAdialog,NULL,NULL};

const Commands  RFAMPCmdArray[] = {
// Start of command block
//
// General RFamp and QUAD commands
//
  {"SRFAENA", CMDfunctionStr, 2, (char *)RFAsetENA},         // Sets the RF system enable mode, ON or OFF
  {"GRFAENA", CMDfunction, 1, (char *)RFAgetENA},            // Returns the RF system enable mode, ON or OFF
  {"SRFAFREQ", CMDfunction, 2, (char *)RFAsetFreq},          // Sets the RF system frequency
  {"GRFAFREQ", CMDfunction, 1, (char *)RFAgetFreq},          // Returns the RF frequency
  {"SRFAK", CMDfunctionStr, 2, (char *)RFAsetK},             // Sets the resolving DC voltage ratio
  {"GRFAK", CMDfunction, 1, (char *)RFAgetK},                // Returns the resolving DC voltage ratio
  {"SRFAMOD", CMDfunctionStr, 2, (char *)RFAsetMode},        // Sets the RF system to open or closed loop
  {"GRFAMOD", CMDfunction, 1, (char *)RFAgetMode},           // Returns the RF mode state, open or closed
  {"SRFADRV", CMDfunctionStr, 2, (char *)RFAsetDrive},       // Sets the RF drive level to 0 to 100 %
  {"GRFADRV", CMDfunction, 1, (char *)RFAgetDrive},          // Returns the RF drive level
  {"SRFALEV", CMDfunctionStr, 2, (char *)RFAsetLevel},       // Sets the RF output voltage setpoint
  {"GRFALEV", CMDfunction, 1, (char *)RFAgetLevel},          // Returns the RF output voltage setpoint
  {"GRFAVPPA", CMDfunction, 1, (char *)RFAgetVPPA},          // Returns the RF output A actual level
  {"GRFAVPPB", CMDfunction, 1, (char *)RFAgetVPPB},          // Returns the RF output B actual level
  {"GFRAVPPB", CMDfunction, 1, (char *)RFAgetVPPB},          // Legacy misspelling of GRFAVPPB, retained for
                                                            // compatibility. Use GRFAVPPB in new host code.
  {"GRFAPWR", CMDfunction, 1, (char *)RFAgetPWR},            // Returns the RF amp RF forward pwr
  {"SRFARNG", CMDfunctionStr, 2, (char *)RFAsetRange},       // Sets the QUAD RF maximum RF level
  {"GRFARNG", CMDfunction, 1, (char *)RFAgetRange},          // Returns the QUAD RF maximum RF level
  {"SRFAPB", CMDfunctionStr, 2, (char *)RFAsetPoleBias},     // Sets the pole bias DC
  {"GRFAPB", CMDfunction, 1, (char *)RFAgetPoleBias},        // Returns the pole bias DC
  {"SRFARDC", CMDfunctionStr, 2, (char *)RFAsetResolvingDC}, // Sets the resolving DC + and - voltages using DC bias channels 1 and 2
  {"GRFARDC", CMDfunction, 1, (char *)RFAgetResolvingDC},    // Returns the resolving DC + and - voltages using DC bias channels 1 and 2
  {"SRFAR0", CMDfunctionStr, 2, (char *)RFAsetRo},           // Sets the Ro value in mm
  {"GRFAR0", CMDfunction, 1, (char *)RFAgetRo},              // Returns the Ro value in mm
  {"SRFAMZ", CMDfunctionStr, 2, (char *)RFAsetMZ},           // Sets the m/z in amu, NAK outside the SRFAMZMIN/SRFAMZMAX limits
  {"GRFAMZ", CMDfunction, 1, (char *)RFAgetMZ},              // Returns the m/z in amu
  {"SRFAMZMIN", CMDfunctionStr, 2, (char *)RFAsetMZmin},     // Sets the minimum m/z, module,value. RAM only, default 10
  {"GRFAMZMIN", CMDfunction, 1, (char *)RFAgetMZmin},        // Returns the minimum m/z
  {"SRFAMZMAX", CMDfunctionStr, 2, (char *)RFAsetMZmax},     // Sets the maximum m/z, module,value. RAM only, default 5000
  {"GRFAMZMAX", CMDfunction, 1, (char *)RFAgetMZmax},        // Returns the maximum m/z
  {"SRFARES", CMDfunctionStr, 2, (char *)RFAsetRes},         // Sets the resolution in AMU
  {"GRFARES", CMDfunction, 1, (char *)RFAgetRes},            // Returns the resolution in AMU
  {"RFAQUPDATE", CMDfunction, 1, (char *)RFAupdateQUAD},     // Updates the QUAD parameters
  {"GRFASPT", CMDfunction, 1, (char *)RFAgetSetPointTiming}, // Time RFAsetScanPoint takes, module. Returns points,avgTotalUs,minTotalUs,maxTotalUs,avgUpdateUs,avgRFUs,avgDCUs
  {"RRFASPT", CMDfunction, 1, (char *)RFAresetSetPointTiming},// Reset the RFAsetScanPoint timing counters, module
  {"GRFAPRB", CMDfunction, 1, (char *)RFAgetPoleReadbacks},  // Rev 3 DC supply readbacks, module. Returns board,address then raw counts and volts for P1,P2,HV+,HV-
  {"RFAACQ", CMDfunctionLine, 1, (char *)RFAacquire},        // Report last point and acquire,module,mz,delta,dwell
  {"SRFAGAIN", CMDfunctionStr, 2, (char *)RFAsetGain},       // Sets RF head level control gain, HIGH or LOW (HIGH is high voltage range)
  {"GRFAGAIN", CMDfunction, 1, (char *)RFAreturnGain},       // Returns RF head level control gain, HIGH or LOW
  {"RRFAAMP", CMDfunction, 1, (char *)RFAreport},            // Reports RF amplifier parameters
  {"SRFADCCH", CMDfunction, 2, (char *)RFAsetDCBchan},       // Sets the RF quad dc bias channel used for resolving DC
  {"GRFADCCH", CMDfunction, 1, (char *)RFAgetDCBchan},       // Reports the RF quad dc bias channel used for resolving DC
  {"SRFDRVZ", CMDfunctionStr, 2, (char *)RFsetDrvZero},      // Sets the RF drive zero point in percentage
  {"SRDCENA", CMDbool, 1, (char *)&ResolvingDCenable},       // Sets the enable resolving DC enable flag, true or false
  {"GRDCENA", CMDbool, 0, (char *)&ResolvingDCenable},       // Returns the enable resolving DC enable flag status
  {"SRFAAR", CMDfunctionStr, 2, (char *)RFAsetAutoRange},    // Sets RF head level auto range flag, TRUE to enable, FALSE to disable
  {"GRFAAR", CMDfunction, 1, (char *)RFAgetAutoRange},       // Returns RF head level control flag
// RF level detection frequency compensation
  {"SRFACP", CMDfunctionStr, 2, (char *)RFAsetFreqComp},     // Sets RF head frequency compensation flag, TRUE to enable, FALSE to disable
  {"GRFACP", CMDfunction, 1, (char *)RFAgetFreqComp},        // Returns RF head frequency compensation flag
  {"SRFACPF", CMDfunction, 2, (char *)RFAsetCalFreq},        // Sets RF head frequency compensation calibration frequency
  {"GRFACPF", CMDfunction, 1, (char *)RFAgetCalFreq},        // Returns RF head frequency compensation calibration frequency
  {"SRFACPG", CMDfunctionStr, 2, (char *)RFAsetCompG},       // Sets RF head frequency compensation gain factor
  {"GRFACPG", CMDfunction, 1, (char *)RFAgetCompG},          // Returns RF head frequency compensation gain factor
// RF amp / quad auto tune
  {"SRFATUNE", CMDfunction, 1, (char *)setQuadAT},           // Start auto tune for selected module
  {"SRFATUNER", CMDfunction, 1, (char *)setQuadATR},         // Start auto tune for selected module, with reporting to console
  {"SRFATMINF", CMDint, 1, (char *)&quadATminF},             // Set auto tune start frequency
  {"GRFATMINF", CMDint, 0, (char *)&quadATminF},             // Return auto tune start frequency
  {"SRFATMAXF", CMDint, 1, (char *)&quadATmaxF},             // Set auto tune stop frequency
  {"GRFATMAXF", CMDint, 0, (char *)&quadATmaxF},             // Return auto tune stop frequency
  {"SRFATHP", CMDint, 1, (char *)&quadAThighP},              // Set the auto tune max drive mode level
  {"GRFATHP", CMDint, 0, (char *)&quadAThighP},              // Return the auto tune max drive mode level
  {"SRFATSTEP", CMDint, 1, (char *)&quadATmaxStep},           // Set auto tune coarse frequency step, Hz
  {"GRFATSTEP", CMDint, 0, (char *)&quadATmaxStep},           // Return auto tune coarse frequency step, Hz
  {"SRFATSTARTDLY", CMDint, 1, (char *)&quadATstartDelay},    // Set auto tune sweep start delay, 100mS units
  {"GRFATSTARTDLY", CMDint, 0, (char *)&quadATstartDelay},    // Return auto tune sweep start delay, 100mS units
  {"SRFATFINEDLY", CMDint, 1, (char *)&quadATfineDelay},      // Set auto tune fine pass per step delay, 100mS units
  {"GRFATFINEDLY", CMDint, 0, (char *)&quadATfineDelay},      // Return auto tune fine pass per step delay, 100mS units
  {"SRFATDLY", CMDint, 1, (char *)&quadATstepDelay},          // Set auto tune per step settling delay, 100mS units
  {"GRFATDLY", CMDint, 0, (char *)&quadATstepDelay},          // Return auto tune per step settling delay, 100mS units
  {"SRFARNGHYST", CMDfloat, 1, (char *)&RFArangeHyst},       // Set level detector range switch hysteresis, as a
                                                            // fraction of RangeThreshold. Range switches up at
                                                            // RangeThreshold and back down at this fraction of it.
                                                            // Valid range 0 to 1, default 0.90. Not saved
  {"GRFARNGHYST", CMDfloat, 0, (char *)&RFArangeHyst},       // Return the range switch hysteresis fraction
  {"SRFATSWR", CMDbool, 1, (char *)&quadATuseSWR},           // If TRUE auto tune uses SWR on second phase
  {"GRFATSWR", CMDbool, 0, (char *)&quadATuseSWR},           // Returns the auto tune SWR second tune phase flag
// Configutation commands
  {"SRFAREV3", CMDfunction, 1, (char *)setRFArev3},          // Set selected module to rev 3, adjust initial calibration parameters
  {"CALRFAPS", CMDfunction, 1, (char *)calRFApoleSupplies},  // Calibrates the Rev 3 pole power supplies
  {"GRFAPV",   CMDfunction, 2, (char *)RFAgetPoleV},         // Returns a pole readback voltage, module,pole. Pole 1 or 2. Rev 1/2 use the DC bias channels
  {"GRFAHV",   CMDfunctionStr, 2, (char *)RFAgetHV},         // Returns a supply readback voltage, module,POS|NEG. Rev 1/2 return ON|OFF
  {"SRFARBADR",CMDfunction, 2, (char *)RFAsetRBadr},         // Rev 3, set the readback ADC TWI address, module,address. Decimal,
                                                            // default 32 (0x20). Saved with SAVEM,RFA
  {"GRFARBADR",CMDfunction, 1, (char *)RFAgetRBadr},         // Rev 3, return the readback ADC TWI address, decimal
  {"SRFARBBRD",CMDfunction, 2, (char *)RFAsetRBbrd},         // Rev 3, set the board select (0 or 1) of the HV module that
                                                            // holds the readback ADC, module,board. Saved with SAVEM,RFA
  {"GRFARBBRD",CMDfunction, 1, (char *)RFAgetRBbrd},         // Rev 3, return the readback ADC board select
  {"RRFAREV3", CMDfunction, 1, (char *)RFAreportRev3},       // Rev 3, report the readback ADC address, board, channel numbers
                                                            // and calibration, the pole DAC calibration, and one raw read
// End of table marker
  {0},
};

CommandList RFAMPCmdList = { (Commands *)RFAMPCmdArray, NULL };

// The setRFADAC function configures a digital-to-analog converter (DAC) for a specified board and channel, 
// converting a given float value to counts based on the DAC's characteristics and settings. It handles both 
// 18-bit DAC mode and standard operations, utilizing different methods (Set_18bitDAC and AD5625) depending 
// on the board revision and channel type.
void setRFADAC(int brd, int channel, float value, float gc)
{
   if(RFAarray[brd]->Rev == 3)
   {
      // Only DRIVE and SETPOINT are routed to 18 bit DACs on rev 3. AUX1 and AUX2
      // are not: passing them through would place their channel numbers (2 and 3)
      // on the CPLD shift register, toggling RFAcpldCLOSED and RFAcpldRANGE.
      int ch;
      if(channel == RFAdacDRIVE)         ch = RFAcpldCS_RFD;
      else if(channel == RFAdacSETPOINT) ch = RFAcpldCS_RFSP;
      else
      {
         AD5625(RFAarray[brd]->DACadr,channel,Value2Counts(value,&RFAarray[brd]->DACchans[channel],gc),3);
         return;
      }
      // Here for 18 bit DAC mode
      if((channel == RFAdacSETPOINT) && ((RFACPLDimage[brd] & (1<<RFAcpldRANGE))) == 0)
      {
         Set_18bitDAC(brd,ch,Value2Counts(value,&RFAarray[brd]->DACchansLR,gc,RFAdac18BITMAX));
         return;
      }
      Set_18bitDAC(brd,ch,Value2Counts(value,&RFAarray[brd]->DACchans[channel],gc,RFAdac18BITMAX));
      return;
   }
   if((channel == RFAdacSETPOINT) && ((RFACPLDimage[brd] & (1<<RFAcpldRANGE))) == 0)
   {
      AD5625(RFAarray[brd]->DACadr,RFAdacSETPOINT,Value2Counts(value,&RFAarray[brd]->DACchansLR,gc),3);
      return;
   }
   AD5625(RFAarray[brd]->DACadr,channel,Value2Counts(value,&RFAarray[brd]->DACchans[channel],gc),3);
}

void StartAutoTune(void)
{
  quadTuneRequest = true;
  quadTuneBrd     = SelectedRFAboard;
  quadTuneReport  = false;
}

void UpdateLowRangeMenu(void)
{
  LowRangeCalPrep();
  DialogBoxDisplay(&RFAdialog);
}

void LowRangeCalPrep(void)
{
  RFArangeHoldBrd = SelectedRFAboard;
  SetRangeLow(SelectedRFAboard);
  // Set the UI range message text
//  sprintf(RFcalP1," %4.0f V", rfad.RangeThreshold * .25);
  sprintf(RFcalP1," %4.0f V", 20.0);
  // Calibrate the low range at RangeThreshold, not at 0.75 of it. RangeThreshold is where
  // the low range hands over to the high range, and the high range is calibrated at the
  // same level, so both fits pass through this one physical point and meet there.
  sprintf(RFcalP2," %4.0f V", rfad.RangeThreshold);
}

void HighRangeCalPrep(void)
{
  RFArangeHoldBrd = SelectedRFAboard;
  SetRangeHigh(SelectedRFAboard);
  // Set the UI range message text
  // Lower high range point is RangeThreshold, shared with the low range calibration.
  // Previously 0.25 of full scale, which left the high range extrapolating below its
  // lowest calibration point over the whole region where it is actually used.
  sprintf(RFcalP1," %4.0f V", rfad.RangeThreshold);
  sprintf(RFcalP2," %4.0f V", rfad.FullScale * .75);
}

float GetAverageV(void)
{
  float V =  Counts2Value(AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLA, 100),&RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLA]);
  V += Counts2Value(AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLB, 100),&RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLB]);
  return(V/2.0);
}
float GetAverageVLR(void)
{
  float V =  Counts2Value(AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLA, 100),&RFAarray[SelectedRFAboard]->ADCchansLR[0]);
  V += Counts2Value(AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLB, 100),&RFAarray[SelectedRFAboard]->ADCchansLR[1]);
  return(V/2.0);
}
uint16_t CaledFlag = 0;
void RFdrvCalPrep(void) { RFAD->Drive = rfad.Drive = RFAD->SetPoint = rfad.SetPoint = 0; }
void RFpP1read(void)    { SelectBoard(SelectedRFAboard); VpP1adc   = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLA, 100); CaledFlag |= 1; }
void RFpP2read(void)    { SelectBoard(SelectedRFAboard); VpP2adc   = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLA, 100); CaledFlag |= 2; }
void RFnP1read(void)    { SelectBoard(SelectedRFAboard); VnP1adc   = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLB, 100); CaledFlag |= 4; }
void RFnP2read(void)    { SelectBoard(SelectedRFAboard); VnP2adc   = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLB, 100); CaledFlag |= 8; }
void RFpP1readLR(void)  { SelectBoard(SelectedRFAboard); VpP1adcLR = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLA, 100); CaledFlag |= 64; }
void RFpP2readLR(void)  { SelectBoard(SelectedRFAboard); VpP2adcLR = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLA, 100); CaledFlag |= 128; }
void RFnP1readLR(void)  { SelectBoard(SelectedRFAboard); VnP1adcLR = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLB, 100); CaledFlag |= 256; }
void RFnP2readLR(void)  { SelectBoard(SelectedRFAboard); VnP2adcLR = AD7998(RFAarray[SelectedRFAboard]->ADCadr, RFAadcRFLB, 100); CaledFlag |= 512; }
void RFspP1read(void)   { SelectBoard(SelectedRFAboard); SP1 = rfad.SetPoint; SP1V = GetAverageV(); CaledFlag |= 16; }
void RFspP2read(void)   { SelectBoard(SelectedRFAboard); SP2 = rfad.SetPoint; SP2V = GetAverageV(); CaledFlag |= 32; }
void RFspP1readLR(void) { SelectBoard(SelectedRFAboard); SP1LR = rfad.SetPoint; SP1VLR = GetAverageVLR(); CaledFlag |= 1024; }
void RFspP2readLR(void) { SelectBoard(SelectedRFAboard); SP2LR = rfad.SetPoint; SP2VLR = GetAverageVLR(); CaledFlag |= 2048; }
void RFampCalibrate(void)
{
  // The calibration pages are done with the range; hand it back to SelectRange.
  RFArangeHoldBrd = -1;
  RFAupdate       = true;
  RFAD->Drive = rfad.Drive = 0;
  RFAD->SetPoint = rfad.SetPoint = 0;

  if((CaledFlag & 0x03) == 0x03)
  {
     // High range spans RangeThreshold to 0.75 * FullScale. The lower point is shared
     // with the low range calibration so the two ranges agree at the crossover.
     if((RFAD->FullScale * 0.75 - RFAD->RangeThreshold) > 0.0)
     {
       RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLA].m = (float)(VpP2adc - VpP1adc) / (RFAD->FullScale * 0.75 - RFAD->RangeThreshold);
       RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLA].b = (float)VpP1adc - RFAD->RangeThreshold * RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLA].m;
     }
     else DisplayMessage("Bad range thres!");
     CaledFlag &= ~0x03;
  }
  if((CaledFlag & 0x0C) == 0x0C)
  {
     // High range spans RangeThreshold to 0.75 * FullScale. The lower point is shared
     // with the low range calibration so the two ranges agree at the crossover.
     if((RFAD->FullScale * 0.75 - RFAD->RangeThreshold) > 0.0)
     {
       RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLB].m = (float)(VnP2adc - VnP1adc) / (RFAD->FullScale * 0.75 - RFAD->RangeThreshold);
       RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLB].b = (float)VnP1adc - RFAD->RangeThreshold * RFAarray[SelectedRFAboard]->ADCchans[RFAadcRFLB].m;
     }
     else DisplayMessage("Bad range thres!");
     CaledFlag &= ~0x0C;
  }
  if((CaledFlag & 0x30) == 0x30)
  {
     int c1 = Value2Counts(SP1, &RFAarray[SelectedRFAboard]->DACchans[RFAdacSETPOINT]);
     int c2 = Value2Counts(SP2, &RFAarray[SelectedRFAboard]->DACchans[RFAdacSETPOINT]);
     // SP1 = (c1 - b)/m, SP2 = (c2 - b)/m
     RFAarray[SelectedRFAboard]->DACchans[RFAdacSETPOINT].m = (float)(c1 - c2)/(SP1V - SP2V);
     RFAarray[SelectedRFAboard]->DACchans[RFAdacSETPOINT].b = (float)c1 - SP1V * RFAarray[SelectedRFAboard]->DACchans[RFAdacSETPOINT].m;
     CaledFlag &= ~0x30;
  }
  // Low range calibration
  if((CaledFlag & 0xC0) == 0xC0)
  {

     // Low range spans 20V to RangeThreshold. The upper point is shared with the high
     // range calibration; the fit is anchored on it so the crossover is the one level
     // both ranges reproduce exactly.
     if((RFAD->RangeThreshold - 20.0) > 0.0)
     {
       RFAarray[SelectedRFAboard]->ADCchansLR[RFAadcRFLA-RFAadcLR_BASE].m = (float)(VpP2adcLR - VpP1adcLR) / (RFAD->RangeThreshold - 20.0);
       RFAarray[SelectedRFAboard]->ADCchansLR[RFAadcRFLA-RFAadcLR_BASE].b = (float)VpP2adcLR - RFAD->RangeThreshold * RFAarray[SelectedRFAboard]->ADCchansLR[RFAadcRFLA-RFAadcLR_BASE].m;
     }
     else DisplayMessage("Bad range thres!");
     CaledFlag &= ~0xC0;
  }
  if((CaledFlag & 0x300) == 0x300)
  {

     // Low range spans 20V to RangeThreshold. The upper point is shared with the high
     // range calibration; the fit is anchored on it so the crossover is the one level
     // both ranges reproduce exactly.
     if((RFAD->RangeThreshold - 20.0) > 0.0)
     {
       RFAarray[SelectedRFAboard]->ADCchansLR[RFAadcRFLB-RFAadcLR_BASE].m = (float)(VnP2adcLR - VnP1adcLR) / (RFAD->RangeThreshold - 20.0);
       RFAarray[SelectedRFAboard]->ADCchansLR[RFAadcRFLB-RFAadcLR_BASE].b = (float)VnP2adcLR - RFAD->RangeThreshold * RFAarray[SelectedRFAboard]->ADCchansLR[RFAadcRFLB-RFAadcLR_BASE].m;
     }
     else DisplayMessage("Bad range thres!");
     CaledFlag &= ~0x300;
  }
  if((CaledFlag & 0xC00) == 0xC00)
  {
     int c1 = Value2Counts(SP1LR, &RFAarray[SelectedRFAboard]->DACchansLR);
     int c2 = Value2Counts(SP2LR, &RFAarray[SelectedRFAboard]->DACchansLR);
     // SP1 = (c1 - b)/m, SP2 = (c2 - b)/m
     RFAarray[SelectedRFAboard]->DACchansLR.m = (float)(c1 - c2)/(SP1VLR - SP2VLR);
     RFAarray[SelectedRFAboard]->DACchansLR.b = (float)c1 - SP1VLR * RFAarray[SelectedRFAboard]->DACchansLR.m;
     CaledFlag &= ~0xC00;
  }
  // Push the new coefficients into the dialog copy.
  //
  // RFampCalibrate writes into *RFAD, but rfad still holds the coefficients from before
  // the calibration, and RFA_loop starts with "if(RFAdialog.Changed) *RFAD = rfad;".
  // rfad is a full RFAdata, so that assignment carries ADCchans, ADCchansLR, DACchans and
  // DACchansLR with it: the next edit of any entry while the RF dialog is up would put the
  // old calibration straight back over the new one, with no indication anything had
  // happened. Resynchronise here so the two copies agree.
  rfad = *RFAD;
}

bool isRangeHigh(int brd)
{
  if((RFACPLDimage[brd] & (1<<RFAcpldRANGE)) != 0) return true;
  return false;
}

void SetRangeHigh(int brd, bool Send)
{
   RFACPLDimage[brd] |= 1<<RFAcpldRANGE;
   if(Send) SendFRAcpldCommand(RFAarray[brd]->CPLDspi, RFACPLDimage[brd]);  
}

void SetRangeLow(int brd, bool Send)
{
   RFACPLDimage[brd] &= ~(1<<RFAcpldRANGE);
   if(Send) SendFRAcpldCommand(RFAarray[brd]->CPLDspi, RFACPLDimage[brd]);  
}

// Channels 11, and 12 are the DC bias poles
// In the CPLD decoding the address lines
// - P1 = 5, 11 is the internal shift register bit
// - P2 = 6, 12 is the internal shift register bit
//
// - RFD = 1, 9 is the internal shift register bit
// - RFSP = 2, 10 is the internal shift register bit
// This DAC is an AD5680, 18 bit, 0 to 5V output.
//
// CS_x asserts on (BRDSEL AND address match AND latched enable bit) per the CPLD
// equations. It is NOT gated by the SPI CS line, so the enable bit is armed only for
// the duration of this transaction and cleared on the way out. RFACPLDimage[] must
// never carry these bits persistently.
//
// SetAddress(0) is what raises SYNC and is therefore the AD5680 output update edge;
// the part has no LDAC pin. It must happen before the enable bit is cleared.
//
// The pole (DC bias) DACs have 200 ohms in series with SYNC, which slows its edges, so SYNC
// is given RFAdac18CSDLYuS to settle after it falls, before it rises, and after it rises.
// Added October 29, 2026 while chasing a P2 pole DAC that stops responding after scans.
#define RFAdac18CSDLYuS  2

void Set_18bitDAC(int brd, int DACchannel, int value)
{
  AtomicBlock< Atomic_RestoreState > a_Block;
  int addr;

  // An out of range count shifts into the AD5680 PD1:PD0 bits, which powers the
  // output down (value > max) or three-states it (value < 0), rather than simply
  // producing a wrong voltage. Clamp hard.
  if(value < 0)                value = 0;
  if(value > RFAdac18BITMAX)   value = RFAdac18BITMAX;

  if(DACchannel == RFAcpldCS_RFD)       addr = RFAcpldADD_RFD;
  else if(DACchannel == RFAcpldCS_RFSP) addr = RFAcpldADD_RFSP;
  else if(DACchannel == RFAcpldCS_P1)   addr = RFAcpldADD_P1;
  else if(DACchannel == RFAcpldCS_P2)   addr = RFAcpldADD_P2;
  else return;                          // Not a valid 18 bit DAC select, nothing armed yet
  // Send Data. AD5680 clocks data on the falling edge, SPI mode 2, divider 12. The bytes go out on
  // the SPI default channel (BOARD_SPI_DEFAULT_SS), the channel this has always used; the CPLD
  // decodes the DAC select from the address, so the channel's own chip select pin plays no part.
  // That channel is also the display's, and the display driver sets its mode and divider only once
  // at startup, so the channel's configuration register is saved here and restored afterwards. The
  // old SPI.setDataMode/setClockDivider calls left it in mode 2 at divider 12 for every later
  // display write. The register is written directly so the SPI library's stored settings for the
  // display's channel are not changed either.
  // The mode is switched before SYNC falls and restored only after SYNC rises: the display runs
  // mode 0, so a switch inside the SYNC window could move SCLK while the DAC is selected.
  const uint32_t spiCh   = BOARD_PIN_TO_SPI_CHANNEL(BOARD_SPI_DEFAULT_SS);
  const uint32_t savedCSR = SPI0->SPI_CSR[spiCh];
  SPI0->SPI_CSR[spiCh] = SPI_MODE2 | SPI_CSR_CSAAT | SPI_CSR_SCBR(12) | SPI_CSR_DLYBCT(1);
  // Arm the chip select enable for this DAC
  SendFRAcpldCommand(RFAarray[brd]->CPLDspi, RFACPLDimage[brd] | (1 << DACchannel));
  // Assert CS by placing the decoded address on the bus
  SetAddress(addr);
  delayMicroseconds(RFAdac18CSDLYuS);
  value <<= 2;
  uint8_t *b = (uint8_t *)&value;
  SPI.transfer(b[2]);
  SPI.transfer(b[1]);
  SPI.transfer(b[0]);
  delayMicroseconds(RFAdac18CSDLYuS);
  // Raise CS
  SetAddress(0);
  delayMicroseconds(RFAdac18CSDLYuS);
  SPI0->SPI_CSR[spiCh] = savedCSR;
  SendFRAcpldCommand(RFAarray[brd]->CPLDspi, RFACPLDimage[brd] & ~(1 << DACchannel));
}

// This function will look at the Setpoint value and select the proper range
// using the threshold value. 
// This function only sets the range flags, the processing loop will update the hardware
// If AutoRange is not enabled this function will take no action.
// If the system is disable or in open loop mode this function will take no action.
void SelectRange(int brd, float Setpoint)
{
  // A calibration page owns the range while it is up; see RFArangeHoldBrd.
  if(brd == RFArangeHoldBrd) return;
  if(!RFAarray[brd]->AutoRangeEna) return;
  // Mode is true for open loop, and the open loop path pins the range high, so this
  // only ever runs in closed loop.
  if((!RFAarray[brd]->Enabled) || (RFAarray[brd]->Mode)) return;
  float thr = RFAarray[brd]->RangeThreshold;
  // A hysteresis outside (0,1) leaves no dead band: at exactly 1.0 the switch down
  // threshold equals the switch up threshold, which is the chatter this exists to
  // prevent. Fall back rather than act on it.
  float h = RFArangeHyst;
  if((h <= 0.0) || (h >= 1.0)) h = 0.90;
  // isRangeHigh reads the CPLD image, which is the actual current range, so the decision
  // is made from where the hardware is rather than from where the setpoint was last pass.
  if(!isRangeHigh(brd))
  {
    if(Setpoint > thr) SetRangeHigh(brd, false);
  }
  else
  {
    if(Setpoint < (thr * h)) SetRangeLow(brd, false);
  }
}

// Set the QUADupdate flag to cause QUAD parameters to be recalcualted and update
// the parameters.
void SetUpdateFlag(void)
{
  QUADupdateFlag = true;
}

// Calculate the RF and DC parameters for the selected QUAD.
// This function sets the values in the data structures that will flag the processing loops
// to perform the updates. The hardware updates could be delayed up to 100 mS.
//
// Called by SRFAMZ, SRFARES, SRFAR0, SRFAK and SQCRSF so a change is applied without
// a separate RFAQUPDATE. Not by SRFAFREQ: an RF amp that is not driving a quad has its level
// set directly, and recalculating on a frequency change would replace it with the m/z level.
// After SRFAFREQ on a quad send RFAQUPDATE. Any of these replaces a level or resolving DC set
// directly with SRFALEV or SRFARDC.
void QUADupdate(int brd)
{
  double c = (float)RFAarray[brd]->Freq * (float)RFAarray[brd]->Freq * RFAarray[brd]->mz * (RFAarray[brd]->Ro/1000) * (RFAarray[brd]->Ro/1000);
  RFAarray[brd]->SetPoint = (0.000000072226 * c) * 2;
  float DCV = RFAarray[brd]->SetPoint / (2 * RFAarray[brd]->K);  // 0.000000012122 * c;
  // Resolution: DC is set to the apex value for mass (m - Res), with Res scaled so one amu of
  // Res gives one amu of peak width, see Resolution scaling in QUADscan.h. At or below Res the
  // quad runs RF only (DC 0); this previously left the full apex DC, no transmission.
  float delta = ((RFAarray[brd]->mz - QUADresEffective(brd, RFAarray[brd]->Res)) / RFAarray[brd]->mz);
  if(delta < 0) delta = 0;
  DCV *= delta;
  RFAarray[brd]->ResolvingDC = DCV;  
}

// Called when user selects mode (open or closed) number and/or the UI updates
void RFAmodeSelected(void)
{
  if(rfad.Mode)
  {
    // Open loop
    RFAdialogEntriesPage1[4] = RFAdialogEntryDrive;
  }
  else
  {
    // Closed loop
    RFAdialogEntriesPage1[4] = RFAdialogEntrySetPoint;
    RFAdialogEntriesPage1[4].Max = RFAarray[SelectedRFAboard]->FullScale;
  }
  // If this page of the dialog is displayed update
  if(ActiveDialog->Entry == RFAdialogEntriesPage1)
  {
    if (RFAdialogEntriesPage1[4].Name != NULL) DisplayDialogEntryNames(&RFAdialog.w, &RFAdialogEntriesPage1[4], false);
  }  
}

// Called when user user selects a module number and/or the UI updates
void RFAmoduleSelected(void)
{
  // Convert module number to Selected board and define selected board
  if(RFAmodule == 1)
  {
    if(RFAarray[0] != 0) SelectedRFAboard = 0;
    else if(RFAarray[1] != 0) SelectedRFAboard = 1;
  }
  if(RFAmodule == 2)
  {
    if((RFAarray[0] != 0) && (RFAarray[1] != 0)) SelectedRFAboard = 1;
  }
  rfad = *RFAD;
  RFAmzLimitsToUI();
  // Setup menu based on loop mode
  RFAmodeSelected();
  SetupRFAentries();
  // Update the page if displayed
  if(ActiveDialog->Entry == RFAdialogEntriesPage1) DialogBoxDisplay(&RFAdialog);
}

void SaveRFAsettings(void)
{
  bool Success = true;
  
  if(RFAarray[SelectedRFAboard] != NULL)
  {
    SelectBoard(SelectedRFAboard);
    if(WriteEEPROM(RFAarray[SelectedRFAboard], RFAarray[SelectedRFAboard]->EEPROMadr, 0, sizeof(RFAdata)) != 0) Success = false;
  } 
  if(Success)
  {
    DisplayMessage("Parameters Saved!",2000);
  }
  else DisplayMessage("Error saving!",2000);
}

void RestoreRFAsettings(void)
{
  RestoreRFAsettings(false);
}

// Restores one board from its module EEPROM. Returns 0 if restored, 1 if the EEPROM could not
// be read, 2 if the stored name does not match (corrupted or not an RF amp image).
static int RestoreRFAboard(int b)
{
  RFAdata rfa_data;

  if(RFAarray[b] == NULL) return 1;
  SelectBoard(b);
  if(ReadEEPROM(&rfa_data, RFAarray[b]->EEPROMadr, 0, sizeof(RFAdata)) != 0) return 1;
  if(strcmp(rfa_data.Name,RFAarray[b]->Name) != 0) return 2;
  // Here if the name matches so copy the data to the operating data structure
  rfa_data.EEPROMadr = RFAarray[b]->EEPROMadr;
  // Size is read from EEPROM and cannot be trusted. An image written by a newer
  // firmware with a larger RFAdata would overflow the allocation.
  if(rfa_data.Size > (int16_t)sizeof(RFAdata)) rfa_data.Size = sizeof(RFAdata);
  if(rfa_data.Size < 0) rfa_data.Size = 0;
  memcpy(RFAarray[b], &rfa_data, rfa_data.Size);
  RFAarray[b]->Size = sizeof(RFAdata);
  // A stored m/z outside the programmable limits (power up or RESTOREM) has no command to NAK,
  // so it is pulled to the nearest limit
  if(isnan(RFAarray[b]->mz) || (RFAarray[b]->mz < RFAmzMin[b])) RFAarray[b]->mz = RFAmzMin[b];
  if(RFAarray[b]->mz > RFAmzMax[b]) RFAarray[b]->mz = RFAmzMax[b];
  return 0;
}

void RestoreRFAsettings(bool NoDisplay)
{
  int stat;

  if(RFAarray[SelectedRFAboard] == NULL) return;
  stat = RestoreRFAboard(SelectedRFAboard);
  rfad = *RFAarray[SelectedRFAboard];
  RFAmoduleSelected();
  if(NoDisplay) return;
  if(stat == 2) DisplayMessage("Corrupted EEPROM data!",2000);
  else if(stat == 1)  DisplayMessage("Unable to Restore!",2000);
  else DisplayMessage("Parameters Restored!",2000);
  if(ActiveDialog == &RFAdialog) DialogBoxDisplay(&RFAdialog);
}

// SAVEM,RFA. Saves every RF amp module to its EEPROM, the same image as the front panel
// "Save settings" (which saves only the module selected on the front panel).
void SaveRFA2EEPROM(void)
{
  int  brd;
  bool berr = false;

  brd = SelectedBoard();
  for(int b=0; b<2; b++)
  {
    if(RFAarray[b] == NULL) continue;
    SelectBoard(b);
    if(WriteEEPROM(RFAarray[b], RFAarray[b]->EEPROMadr, 0, sizeof(RFAdata)) != 0) berr = true;
  }
  SelectBoard(brd);
  if(berr)
  {
    SetErrorCode(ERR_EEPROMWRITE);
    SendNAK;
    return;
  }
  SendACK;
}

// RESTOREM,RFA. Restores every RF amp module from its EEPROM and applies it, as the front panel
// "Restore settings" does for the selected module. The QUAD mass calibration table is a separate
// record, see RESTOREQCAL. NAKs with ERR_EEPROMREAD if any module failed, the others are restored.
void RestoreRFAfromEEPROM(void)
{
  int  brd;
  bool found = false;
  bool berr = false;

  brd = SelectedBoard();
  for(int b=0; b<2; b++)
  {
    if(RFAarray[b] == NULL) continue;
    found = true;
    if(RestoreRFAboard(b) != 0) berr = true;
  }
  SelectBoard(brd);
  if(!found) BADARG;   // No module of this type
  if(RFAarray[SelectedRFAboard] != NULL)
  {
    rfad = *RFAarray[SelectedRFAboard];
    RFAmoduleSelected();
  }
  // Rewrite everything to the hardware on the next RFA_loop pass
  RFAupdate = true;
  if(berr)
  {
    SetErrorCode(ERR_EEPROMREAD);
    SendNAK;
    return;
  }
  SendACK;
}

void SetDDSfrequency(int8_t addr, uint32_t freq, bool pwrdown = false)
{
  float    fFREQ;
  uint32_t uFREQ;

  // Calculate the ferquency value
  fFREQ = (float)freq/(float)DDSref * 0xFFFFFFFF;
  uFREQ = fFREQ;
  // Write the value to DDS chip, analog devices AD9832
  SetAddress(addr);
  SPI.setDataMode(SPI_CS, SPI_MODE2);
  SPI.transfer(SPI_CS, 0xF8, SPI_CONTINUE);
  SPI.transfer(SPI_CS, 0);
  
  if(pwrdown == false)
  {
     SPI.transfer(SPI_CS, 0x33, SPI_CONTINUE);
     SPI.transfer(SPI_CS, (uFREQ >> 24) & 0xFF);
     SPI.transfer(SPI_CS, 0x22, SPI_CONTINUE);
     SPI.transfer(SPI_CS, (uFREQ >> 16) & 0xFF);
     SPI.transfer(SPI_CS, 0x31, SPI_CONTINUE);
     SPI.transfer(SPI_CS, (uFREQ >> 8) & 0xFF);
     SPI.transfer(SPI_CS, 0x20, SPI_CONTINUE);
     SPI.transfer(SPI_CS, uFREQ & 0xFF);

     SPI.transfer(SPI_CS, 0xC0, SPI_CONTINUE);
     SPI.transfer(SPI_CS, 0);
  }
  SetAddress(0);
}

// This function sends a control word to the control CPLD
void SendFRAcpldCommand(int8_t addr, int16_t cmd)
{
  AtomicBlock< Atomic_RestoreState > a_Block;
  // Set the SPI address
  SetAddress(addr);
  // Send data
  SPI.setDataMode(SPI_CS, SPI_MODE2);
  SPI.transfer(SPI_CS, cmd >> 8, SPI_CONTINUE);
  SPI.transfer(SPI_CS, cmd);
  // Pulse strobe and exit
  digitalWrite(RFAstrobe,HIGH);
  digitalWrite(RFAstrobe,LOW);
  SetAddress(0);  
}

// This function sets up the user interface data sructures based on the selected
// board, this is also the structure index.
// Uses: SelectedRFAboard and RFAstates
void SetupRFAentries(void)
{
  DialogBoxEntry *de;

  if(RFAstates[SelectedRFAboard] == NULL) return;
  // Setup pointers to monitored and calculated values in the states structure
  de = GetDialogEntries(RFAdialogEntriesPage1, "RF+ Vp-p");
  de[0].Value = (void *)&RFAstates[SelectedRFAboard]->RFVPpp;
  de[1].Value = (void *)&RFAstates[SelectedRFAboard]->RFVNpp;
  de[2].Value = (void *)&RFAstates[SelectedRFAboard]->RFpowerFWD;
  de[3].Value = (void *)&RFAstates[SelectedRFAboard]->SWR;
  de = RFAdialogEntriesPage3;
  de[0].Value = (void *)&RFAstates[SelectedRFAboard]->DCV;
  de[1].Value = (void *)&RFAstates[SelectedRFAboard]->DCI;
  de[2].Value = (void *)&RFAstates[SelectedRFAboard]->DCpower;
  de[3].Value = (void *)&RFAstates[SelectedRFAboard]->Temp;
  de[4].Value = (void *)&RFAstates[SelectedRFAboard]->RFV;
  de[5].Value = (void *)&RFAstates[SelectedRFAboard]->RFI;
  de[6].Value = (void *)&RFAstates[SelectedRFAboard]->RFpowerFWD;
  de[7].Value = (void *)&RFAstates[SelectedRFAboard]->RFpowerREF;
  de[8].Value = (void *)&RFAstates[SelectedRFAboard]->SWR;
}

// This function is called at powerup to initiaize the RF amp modules(s).
void RFA_init(int8_t Board, int8_t addr)
{
  int sb = SelectedRFAboard;
  DialogBoxEntry *de = GetDialogEntries(RFAdialogEntriesPage1, "Module");
  
  // Allocate the module data structure based on board number passed
  RFAarray[Board] = new RFAdata;
  RFAstates[Board] = new RFAstate;
  // Init the structure variables
  RFAstates[Board]->ResolvingDC = 0.0;
  RFAstates[Board]->PoleBias = 0.0;  
  RFAstates[Board]->RFVPpp = 0;
  RFAstates[Board]->RFVNpp = 0;
  RFAstates[Board]->PoleV[0] = RFAstates[Board]->PoleV[1] = 0;
  RFAstates[Board]->HVP = RFAstates[Board]->HVN = 0;
  RFAstates[Board]->RBok = false;
  RFAstates[Board]->RFpowerFWD = 0;
  RFAstates[Board]->DCV = 0;
  RFAstates[Board]->DCI = 0;
  RFAstates[Board]->DCpower = 0;
  RFAstates[Board]->Temp = 0;
  RFAstates[Board]->RFV = 0;
  RFAstates[Board]->RFI = 0;
  RFAstates[Board]->RFpowerREF = 0;
  RFAstates[Board]->SWR = 0;
  RFAstates[Board]->ph = 0;
  SelectBoard(Board);
  SelectedRFAboard = Board;
  // Fill the array with default data
  *RFAarray[Board] = RFA_Rev1;
  RFAarray[Board]->EEPROMadr = addr;
  // Restore parameters from module's memory
  if(NormalStartup) RestoreRFAsettings(true);
  SelectedRFAboard = sb;
  // If Rev equals 3 setup the requirements
  if(RFAarray[Board]->Rev == 3)
  {
    // NOTE: the four 18 bit DAC chip select enable bits (RFAcpldCS_*) are deliberately
    // NOT set here. Per the CPLD equations, CS_x asserts on
    //   (BRDSEL AND address match AND latched enable bit)
    // with no gating from the SPI CS line. Leaving an enable latched would let that
    // DAC's select follow the raw address bus. The enables are armed and cleared
    // inside Set_18bitDAC for the duration of a single transaction only.
  }
  // Set full scale limit
  RFAdialogEntrySetPoint.Max = RFAarray[Board]->FullScale;
  // Make sure K is a valid float
  if((fpclassify(RFAarray[Board]->K) != FP_NORMAL) && (fpclassify(RFAarray[Board]->K) != FP_ZERO)) RFAarray[Board]->K = 5.958257713248639;
  // Setup menu and start the thread
  if(NumberOfRFAchannels == 0)
  {
    // Add the commands to the command processor
    AddToCommandList(&RFAMPCmdList);
    AddToCommandList(&QUADscanCmdList);
    pinMode(RFAstrobe, OUTPUT);
    digitalWrite(RFAstrobe, LOW);
    SelectedRFAboard = Board;
    SelectBoard(SelectedRFAboard);
    // Setup the user interface structures for this module
    SetupRFAentries();
    // Setup the menu
    AddMainMenuEntry(&MERFAmonitor);
    if(ActiveDialog == NULL) DialogBoxDisplay(&RFAdialog);
    // Configure Threads
    RFAthread.setName("RFamp");
    RFAthread.onRun(RFA_loop);
    RFAthread.setInterval(100);
    // Add threads to the controller
    control.add(&RFAthread);
  }
  NumberOfRFAchannels++;
  if(NumberOfRFAchannels > 1) de->Max = 2;
  // The CPLD has no reset input (CPLD_CLEA is unconnected), so drive it to a known
  // state explicitly rather than relying on the change detection in RFA_loop.
  SelectBoard(Board);
  SendFRAcpldCommand(RFAarray[Board]->CPLDspi, RFACPLDimage[Board]);
  RFAstates[Board]->CPLDimage = RFACPLDimage[Board];
  SelectBoard(SelectedRFAboard);
  // Load the mass calibration table and QUAD scan parameters, any revision. QUADcalInit
  // zeros the working copy and loads the EEPROM record, or leaves it zeroed if the module
  // has never been calibrated.
  QUADcalInit(Board);
  // ADC m/z input with a digital strobe, a separate module: see RFAmzInput.cpp
  RFAmzInput_init(Board);
}

// Write both quad pole DACs from the current PoleBias and ResolvingDC settings.
// Rev 3 only. Both poles are always written together because each pole voltage is a
// function of both parameters, so there is no meaningful "set just one" operation.
//
// Reads both parameters from the module structure. Every caller of SetPoleBias and
// SetResolvingDC assigns the structure before calling, and the one call site that
// passes explicit zeros is reached only when the module is disabled, where this
// function zeros both anyway.
// Calculate the RF level detector gain compensation factor from the calibration
// frequency and the current operating frequency. Returns 1.0 when compensation is
// disabled. Extracted from three identical copies in RFA_loop, RFAupdateQUAD and
// RFAacquire.
static float RFAgainComp(int brd)
{
  if(!RFAarray[brd]->EnableComp) return 1.0;
  return 1.0 + (RFAarray[brd]->CalFrequency - RFAarray[brd]->Freq)/1000000.0 * RFAarray[brd]->FreqComp;
}

static void RFAupdatePoles(int brd)
{
   float bias = RFAarray[brd]->PoleBias;
   float rdc  = RFAarray[brd]->ResolvingDC;

   if(!ResolvingDCenable)      rdc = 0;
   if(!RFAarray[brd]->Enabled) bias = rdc = 0;
   SelectBoard(brd);
   Set_18bitDAC(brd, RFAcpldCS_P1, Value2Counts( rdc + bias,&RFAarray[brd]->DACresDCCtrl[0],1.0,RFAdac18BITMAX));
   Set_18bitDAC(brd, RFAcpldCS_P2, Value2Counts(-rdc + bias,&RFAarray[brd]->DACresDCCtrl[1],1.0,RFAdac18BITMAX));
}

// Rev 1/2 drive the poles from two adjacent DC bias channels, pole 1 on DCBchan and pole 2 on
// DCBchan+1. Both have to be on the same DC bias board, the code indexes DCCD[firstch+1] on the
// board that holds DCBchan, so a DCBchan on a board's last channel would index past the end of
// DCCD[] (into DCoffset). Returns false if DCBchan does not name a valid pair, else the board
// and the first channel's index on it.
static bool RFAdcbPair(int brd, int *bd, int *firstch)
{
   int b = DCbiasCH2Brd(RFAarray[brd]->DCBchan - 1);
   if(b == -1) return false;
   int ch = (RFAarray[brd]->DCBchan - 1) & 0x07;
   if((ch + 1) >= DCbDarray[b]->NumChannels) return false;
   if(bd != NULL) *bd = b;
   if(firstch != NULL) *firstch = ch;
   return true;
}

void SetPoleBias(int brd, float value)
{
   if(RFAarray[brd]->Rev == 3)
   {
     RFAupdatePoles(brd);
     return;
   }
   // Set the PoleBias value
   int bd, firstch;
   if(RFAdcbPair(brd, &bd, &firstch))
   {
     float rdc = RFAarray[brd]->ResolvingDC;
     if(!ResolvingDCenable) rdc = 0;
     DCbDarray[bd]->DCoffset.VoltageSetpoint =  value;
     DCbDarray[bd]->DCCD[firstch].VoltageSetpoint  =  rdc + value;
     DCbDarray[bd]->DCCD[firstch+1].VoltageSetpoint  = -rdc + value;
     if(GetDCbiasBoard(RFAarray[brd]->DCBchan) == SelectedDCBoard) dcbd.DCoffset.VoltageSetpoint = value;
     if(GetDCbiasBoard(RFAarray[brd]->DCBchan) == SelectedDCBoard) dcbd.DCCD[firstch].VoltageSetpoint =  rdc + value;
     if(GetDCbiasBoard(RFAarray[brd]->DCBchan+1) == SelectedDCBoard) dcbd.DCCD[firstch+1].VoltageSetpoint = -rdc + value;
     DelayMonitoring();
   }  
}

// This function calculates the voltages to be sent to the DCbias channels used for
// resolving DC. The now flag is an optional value (defaults to false) that will 
// force the hardware to update when called, if true.
void SetResolvingDC(int brd, float value, bool now = false)
{
   if(RFAarray[brd]->Rev == 3)
   {
     RFAupdatePoles(brd);
     return;
   }
   // Set the ResolvingDC value
   int bd, firstch;
   if(RFAdcbPair(brd, &bd, &firstch))
   {
     if(!ResolvingDCenable) value = 0;
     DCbDarray[bd]->DCCD[firstch].VoltageSetpoint =  value + DCbDarray[bd]->DCoffset.VoltageSetpoint;
     DCbDarray[bd]->DCCD[firstch+1].VoltageSetpoint = -value + DCbDarray[bd]->DCoffset.VoltageSetpoint;
     if(GetDCbiasBoard(RFAarray[brd]->DCBchan) == SelectedDCBoard) dcbd.DCCD[firstch].VoltageSetpoint =  value + DCbDarray[bd]->DCoffset.VoltageSetpoint;
     if(GetDCbiasBoard(RFAarray[brd]->DCBchan+1) == SelectedDCBoard) dcbd.DCCD[firstch+1].VoltageSetpoint = -value + DCbDarray[bd]->DCoffset.VoltageSetpoint;
     if(now)
     {
       // Update the DCbias hardware, first select the board
       SelectBoard(bd);
       // Convert the value to DAC counts and output the DAC counts
       AD5668(DCbDarray[bd]->DACspi,DCbDarray[bd]->DCCD[firstch].DCctrl.Chan,Value2Counts(DCbDarray[bd]->DCCD[firstch].VoltageSetpoint,&DCbDarray[bd]->DCCD[firstch].DCctrl),3);
       // Repeat for pole 2
       AD5668(DCbDarray[bd]->DACspi,DCbDarray[bd]->DCCD[firstch+1].DCctrl.Chan,Value2Counts(DCbDarray[bd]->DCCD[firstch+1].VoltageSetpoint,&DCbDarray[bd]->DCCD[firstch+1].DCctrl),3);
     }
     DelayMonitoring();
   }
}

// Rev 3 drives resolving DC through its own on board 18 bit DACs, always present. Rev 1/2
// route it through an external DC bias board channel (DCBchan), which the operator has to
// configure with SRFADCCH; if that channel does not resolve to a present board,
// SetResolvingDC's bd==-1 branch quietly does nothing. QUADscanGo calls this first so a
// missing DCBchan on a Rev 1/2 module produces an upfront NAK instead of a scan that runs
// to completion having never moved resolving DC.
bool RFAresolvingDCReady(int brd)
{
   if(RFAarray[brd]->Rev == 3) return true;
   return RFAdcbPair(brd, NULL, NULL);
}

// This is the RF amp processing loop, called by the task scheduler 10 times
// per second.
void RFA_loop(void)
{
  int      brd;
  uint16_t ADCvals[8];
  float    val,gc;
  
  // If the user has changed any values upate the proper data structure
  if (ActiveDialog == &RFAdialog)
  {
    if(ActiveDialog->Changed)
    {
      *RFAD = rfad;
      RFAdialog.Changed = false;
    }
  }
  // Release the calibration range hold whenever neither calibration page is on screen.
  // Doing it here rather than only in the exit callbacks means no navigation path can
  // leave auto ranging switched off for the rest of the session.
  if(RFArangeHoldBrd != -1)
  {
    if((ActiveDialog != &RFAdialog) ||
       ((ActiveDialog->Entry != RFAdialogEntriesCal) && (ActiveDialog->Entry != RFAdialogEntriesCal2)))
    {
      RFArangeHoldBrd = -1;
      RFAupdate       = true;
    }
  }
  // Process all modules in system
  for(brd=0;brd<2;brd++)
  {
    if(RFAarray[brd] == NULL) continue;
    if(RFAstates[brd] == NULL) continue;
    SelectBoard(brd);
    // Calculate the gain compensation factor based on the calibration frequency and the current operating
    // frequency.
    gc = RFAgainComp(brd);

    if(QUADupdateFlag) QUADupdate(brd);
    // Look for any changed values and update
    if((RFAarray[brd]->Enabled != RFAstates[brd]->Enabled) || RFAupdate)
    {
      if(RFAarray[brd]->Enabled)
      {
        SetDDSfrequency(RFAarray[brd]->DDSspi, RFAarray[brd]->Freq,false);
        // Here if enabled so set the drive and SetPoint levels
        // .. Set drive       
        setRFADAC(brd, RFAdacDRIVE,RFAarray[brd]->Drive, 1.0);
        // .. Set the setpoint
        SelectRange(brd, RFAarray[brd]->SetPoint);
        setRFADAC(brd, RFAdacSETPOINT,RFAarray[brd]->SetPoint, gc);
        // .. Set the pole bias and resolving DC
        SetPoleBias(brd,RFAarray[brd]->PoleBias);
        SetResolvingDC(brd,RFAarray[brd]->ResolvingDC);
      }
      else
      {
        // Here if disabled, set drive and setpoint outputs to 0, also set pole bias and resolving DC to 0
        setRFADAC(brd, RFAdacDRIVE,0, 1.0);
        setRFADAC(brd, RFAdacSETPOINT,0, 1.0);
        SetPoleBias(brd,0);
        SetResolvingDC(brd,0);
        SetDDSfrequency(RFAarray[brd]->DDSspi, RFAarray[brd]->Freq,true);
      }
      RFAstates[brd]->Enabled = RFAarray[brd]->Enabled;
      RFAstates[brd]->ResolvingDCenable = ResolvingDCenable;
    }
    if(RFAstates[brd]->ResolvingDCenable != ResolvingDCenable)
    {
      if(RFAarray[brd]->Enabled)
      {
        SetPoleBias(brd,RFAarray[brd]->PoleBias);
        SetResolvingDC(brd,RFAarray[brd]->ResolvingDC);
      }
      RFAstates[brd]->ResolvingDCenable = ResolvingDCenable;
    }
    if((RFAarray[brd]->Freq != RFAstates[brd]->Freq) || RFAupdate)
    {
      // Set the frequency
      SetDDSfrequency(RFAarray[brd]->DDSspi, RFAarray[brd]->Freq);
      RFAstates[brd]->Freq = RFAarray[brd]->Freq;
    }
    if((RFAarray[brd]->Drive != RFAstates[brd]->Drive) || RFAupdate)
    {
      // Set the drive level if enabled
      if(RFAarray[brd]->Enabled) setRFADAC(brd, RFAdacDRIVE,RFAarray[brd]->Drive, 1.0);
      RFAstates[brd]->Drive = RFAarray[brd]->Drive;
    }
    if((RFAarray[brd]->SetPoint != RFAstates[brd]->SetPoint) || RFAupdate)
    {
      // Set the voltage setpoint if enabled
      if(RFAarray[brd]->Enabled) 
      {
        SelectRange(brd, RFAarray[brd]->SetPoint);
        setRFADAC(brd, RFAdacSETPOINT,RFAarray[brd]->SetPoint, gc);
      }
      RFAstates[brd]->SetPoint = RFAarray[brd]->SetPoint;
    }
    if((RFAarray[brd]->PoleBias != RFAstates[brd]->PoleBias) || RFAupdate)
    {
      // Set the PoleBias value
      if(RFAarray[brd]->Enabled) SetPoleBias(brd,RFAarray[brd]->PoleBias);
      RFAstates[brd]->PoleBias = RFAarray[brd]->PoleBias;
    }
    if((RFAarray[brd]->ResolvingDC != RFAstates[brd]->ResolvingDC) || RFAupdate)
    {
      // Set the ResolvingDC value
      if(RFAarray[brd]->Enabled) SetResolvingDC(brd,RFAarray[brd]->ResolvingDC);
      RFAstates[brd]->ResolvingDC = RFAarray[brd]->ResolvingDC;
    }
    if((RFAarray[brd]->Mode != RFAstates[brd]->Mode) || RFAupdate)
    {
      // If this channel is selected for display then update the dialog box
      // to display proper selection, Drive or Setpoint
      if(brd == SelectedRFAboard)
      {
        rfad = *RFAD;
        RFAmodeSelected();
      }
      // Set the loop mode, Open or Closed
      if(RFAarray[brd]->Mode)
      {
        // Here if open loop mode is selected
        // Set range to high if we are in AutoRange mode
        if(RFAarray[brd]->AutoRangeEna) SetRangeHigh(brd, false);
        RFACPLDimage[brd] &= ~(1 << RFAcpldCLOSED); // Closed LED off
        RFACPLDimage[brd] &= ~(1 << RFAcpldDRVSP_SELECT); // Select the drive DAC control
      }
      else
      {
        // Here if closed loop mode is selected
        // Set range
        SelectRange(brd, RFAarray[brd]->SetPoint);
        RFACPLDimage[brd] |= 1 << RFAcpldCLOSED; // Closed LED on
        RFACPLDimage[brd] |= 1 << RFAcpldDRVSP_SELECT; // Select the setpoint DAC control
      }
      RFAstates[brd]->Mode = RFAarray[brd]->Mode;
    }
    if((RFAarray[brd]->Invert != RFAstates[brd]->Invert) || RFAupdate)
    {
      // Set the loop polarity
      if(!RFAarray[brd]->Invert) RFACPLDimage[brd] |= 1 << RFAcpldINVERT;
      else RFACPLDimage[brd] &= ~(1 << RFAcpldINVERT);      
      RFAstates[brd]->Invert = RFAarray[brd]->Invert;
    }
    if((RFACPLDimage[brd] != RFAstates[brd]->CPLDimage) || RFAupdate)
    {
      // Update the CPLD control word
      SendFRAcpldCommand(RFAarray[brd]->CPLDspi, RFACPLDimage[brd]);
      RFAstates[brd]->CPLDimage = RFACPLDimage[brd];
      RFAstates[brd]->SetPoint += 1.0; // Force an update
    }
    // Read the ADC and update all values
    #ifdef TestMode
    // Simulated module, see TestSim.cpp: the ADC returns zeros in TestMode, so the monitor values
    // are modelled instead and the conversion below is skipped
    RFAsimMonitor(brd);
    if(false)
    #else
    if(AD7998(RFAarray[brd]->ADCadr, ADCvals)==0)
    #endif
    {
      val = Counts2Value(ADCvals[RFAadcDCV],&RFAarray[brd]->ADCchans[RFAadcDCV]);
      RFAstates[brd]->DCV = Filter * val + (1-Filter) * RFAstates[brd]->DCV;
      val = Counts2Value(ADCvals[RFAadcDCI],&RFAarray[brd]->ADCchans[RFAadcDCI]);
      RFAstates[brd]->DCI = Filter * val + (1-Filter) * RFAstates[brd]->DCI;
      val = Counts2Value(ADCvals[RFAadcTEMP],&RFAarray[brd]->ADCchans[RFAadcTEMP]);
      RFAstates[brd]->Temp = Filter * val + (1-Filter) * RFAstates[brd]->Temp;
      val = Counts2Value(ADCvals[RFAadcRFV],&RFAarray[brd]->ADCchans[RFAadcRFV]);
      RFAstates[brd]->RFV = Filter * val + (1-Filter) * RFAstates[brd]->RFV;
      val = Counts2Value(ADCvals[RFAadcRFI],&RFAarray[brd]->ADCchans[RFAadcRFI]);
      RFAstates[brd]->RFI = Filter * val + (1-Filter) * RFAstates[brd]->RFI;
      if((RFACPLDimage[brd] & (1<<RFAcpldRANGE)) != 0)
      {
         val = Counts2Value(ADCvals[RFAadcRFLA],&RFAarray[brd]->ADCchans[RFAadcRFLA],gc);
         if(RFAstates[brd]->RFVPpp == -1) RFAstates[brd]->RFVPpp = val;
         else RFAstates[brd]->RFVPpp = Filter * val + (1-Filter) * RFAstates[brd]->RFVPpp;
         val = Counts2Value(ADCvals[RFAadcRFLB],&RFAarray[brd]->ADCchans[RFAadcRFLB],gc);
         if(RFAstates[brd]->RFVNpp == -1) RFAstates[brd]->RFVNpp = val;
         else RFAstates[brd]->RFVNpp = Filter * val + (1-Filter) * RFAstates[brd]->RFVNpp;
      }
      else
      {
         val = Counts2Value(ADCvals[RFAadcRFLA],&RFAarray[brd]->ADCchansLR[RFAadcRFLA-RFAadcLR_BASE],gc);
         if(RFAstates[brd]->RFVPpp == -1) RFAstates[brd]->RFVPpp = val;
         else RFAstates[brd]->RFVPpp = Filter * val + (1-Filter) * RFAstates[brd]->RFVPpp;
         val = Counts2Value(ADCvals[RFAadcRFLB],&RFAarray[brd]->ADCchansLR[RFAadcRFLB-RFAadcLR_BASE],gc);
         if(RFAstates[brd]->RFVNpp == -1) RFAstates[brd]->RFVNpp = val;
         else RFAstates[brd]->RFVNpp = Filter * val + (1-Filter) * RFAstates[brd]->RFVNpp;
      }
      // Calculate the DC power input
      RFAstates[brd]->DCpower = RFAstates[brd]->DCV * RFAstates[brd]->DCI;
      // Calculate RFV powers and SWR
      // ph = arc cos((b^2 + a^2 - c^2)/2*a*b))
      // a = RFV dac counts
      // b = RFI dac counts
      // c = SWR dac counts
      // Forward power = RFV * RFI * cos(ph)
      // Reflected power = RFV * RFI - Forward power
      // T = srt(Reflected power / Forward power)
      // SWR = (1 + T)/(1 - T)
      float a = (float)ADCvals[RFAadcRFV]  / 10000.0;
      float b = (float)ADCvals[RFAadcRFI]  / 10000.0;
      float c = (float)ADCvals[RFAadcSWR]  / 10000.0;
      b *= 1.08;  // correction factor
      // Calibrate by using a 50 ohm load and setting power to a know level then have system calculate all the parameters
      if((2*a*b) == 0) a = 0;
      else a = (b*b + a*a - c*c)/(2*a*b);
      if(a > 1.0) a = 1.0;
      if(a < -1.0) a = -1.0;
      float ph = acos(a);
      RFAstates[brd]->ph = Filter * ph + (1-Filter) * RFAstates[brd]->ph;
      RFAstates[brd]->RFpowerFWD = RFAstates[brd]->RFV * RFAstates[brd]->RFI;
      RFAstates[brd]->RFpowerREF = RFAstates[brd]->RFpowerFWD * sin(RFAstates[brd]->ph);
      if(RFAstates[brd]->RFpowerFWD != 0.0)
      {
         float T = sqrt(RFAstates[brd]->RFpowerREF/RFAstates[brd]->RFpowerFWD);
         RFAstates[brd]->SWR = abs((1.0 + T)/(1.0 - T));
         if(RFAstates[brd]->SWR > 100) RFAstates[brd]->SWR = 100;
      }
    }
    RFArev3Readbacks(brd);
  }
  RFAupdate = false;
  QUADupdateFlag = false;
  SelectBoard(SelectedRFAboard);
  if ((ActiveDialog == &RFAdialog) && (ActiveDialog->Entry != RFAdialogEntriesCal) && (ActiveDialog->Entry != RFAdialogEntriesCal2)) RefreshAllDialogEntries(&RFAdialog);
  rfad = *RFAD;
  quadAutoTune(quadTuneBrd,quadTuneReport);
}

//
// Host serial commands
// 

void RFampNumber(void)
{
  SendACKonly;
  if (!SerialMute) serial->println(NumberOfRFAchannels);  
}

int RFAmodule2board(int Module)
{
  int b=-1;

  if(Module == 1)
  {
    if(RFAarray[0] != NULL) b = 0;
    if((RFAarray[0] == NULL) && (RFAarray[1] != NULL)) b = 1;
  }
  if((Module == 2) && (RFAarray[0] != NULL) && (RFAarray[1] != NULL)) b = 1;
  if(b != -1) return(b);
  SetErrorCode(ERR_BADCMD);
  SendNAK;
  return(b);
}

void RFAsetFreq(int module, int freq)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  if((freq<100000)||(freq>5000000))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;   
     return;        
  }
  RFAarray[b]->Freq = freq;
  SendACK;
}

void RFAgetFreq(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->Freq);     
}

void RFAgetPWR(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAstates[b]->RFpowerFWD);       
}

void RFAsetMode(char *module, char *state)
{
  int b;
  String token;
  
  token = module;
  if((b = RFAmodule2board(token.toInt())) == -1) return;
  token = state;
  if((token != "OPEN") && (token != "CLOSED"))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;   
     return;    
  }
  if(token == "OPEN") RFAarray[b]->Mode = true;
  else RFAarray[b]->Mode = false;
  SendACK;
}

void RFAgetMode(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if(RFAarray[b]->Mode) serial->println("OPEN"); 
  else  serial->println("CLOSED"); 
}

void RFAsetDrive(char *module, char *drive)
{
  int b;
  String token;
  
  token = module;
  if((b = RFAmodule2board(token.toInt())) == -1) return;
  token = drive;
  if((token.toFloat() > 100) || (token.toFloat() < 0))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;   
     return;    
  }
  RFAarray[b]->Drive = token.toFloat();
  SendACK;  
}

void RFAgetDrive(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->Drive); 
}

void RFAsetLevel(char *module, char *level)
{
  int b;
  String token;
  
  token = module;
  if((b = RFAmodule2board(token.toInt())) == -1) return;
  token = level;
  if((token.toFloat() > RFAarray[b]->FullScale) || (token.toFloat() < 0))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;   
     return;    
  }
  RFAarray[b]->SetPoint = token.toFloat();
  SendACK;    
}

void RFAgetLevel(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->SetPoint);   
}

void RFAgetVPPA(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAstates[b]->RFVPpp);     
}

void RFAgetVPPB(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAstates[b]->RFVNpp);       
}

void RFAsetPoleBias(char *Module, char *value)
{
  String token;
  int    b,mod;
  float  v;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  v = token.toFloat();
  if((MIPSconfigData.PowerEnable) && (RFAarray[b]->Enabled)) RFAarray[b]->PoleBias = v;
  SendACK;
}

void RFAgetPoleBias(int Module)
{
  int b;
  
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if((MIPSconfigData.PowerEnable) && (RFAarray[b]->Enabled)) serial->println(RFAarray[b]->PoleBias); 
  else serial->println("0.00");  
}

void RFAsetResolvingDC(char *Module, char *value)
{
  String token;
  int    b,mod;
  float  v;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  v = token.toFloat();
  if((MIPSconfigData.PowerEnable) && (RFAarray[b]->Enabled) && (ResolvingDCenable)) 
  {
    RFAarray[b]->ResolvingDC = v;
    // Update the resolving DC now
    SetResolvingDC(b, RFAarray[b]->ResolvingDC, true);
  }
  SendACK;
}

void RFAgetResolvingDC(int Module)
{
  int b;
  
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if((MIPSconfigData.PowerEnable) && (RFAarray[b]->Enabled) && (ResolvingDCenable)) serial->println(RFAarray[b]->ResolvingDC,3);
  else serial->println("0.00");
}

void RFAsetRange(char *Module, char *value)
{
  String token;
  int    b,mod;
  float  v;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  v = token.toFloat();
  if((v < 500) || (v > 5000))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;   
     return;
  }
  SendACK;
  RFAarray[b]->FullScale = v;
}

void RFAgetRange(int Module)
{
  int b;
  
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->FullScale);
}

// Set quad Ro in mm
void RFAsetRo(char *Module, char *value)
{
  String token;
  int    b,mod;
  float  v;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  v = token.toFloat();
  if((v < 1) || (v > 10))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;   
     return;
  }
  SendACK;
  RFAarray[b]->Ro = v; 
  QUADupdate(b);
}

// Returns the current Ro value in mm
void RFAgetRo(int Module)
{
  int b;
  
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->Ro,3); 
}

// Set target m/z value. This function will calculate the RF and DC parameters based on 
// Ro,Res,RF freq
void RFAsetMZ(char *Module, char *value)
{
  String token;
  int    b,mod;
  float  v;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  v = token.toFloat();
  if(!RFAmzInRange(b, v))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;
     return;
  }
  SendACK;
  RFAarray[b]->mz = v;
  QUADupdate(b);
}

// m/z limits. True if mz is within the module's programmable limits.
bool RFAmzInRange(int brd, float mz)
{
  if((brd < 0) || (brd > 1)) return false;
  if(isnan(mz)) return false;
  return (mz >= RFAmzMin[brd]) && (mz <= RFAmzMax[brd]);
}

// Puts the selected module's limits on the front panel m/z entry, so it cannot be set outside them
static void RFAmzLimitsToUI(void)
{
  DialogBoxEntry *de = GetDialogEntries(RFAdialogEntriesQUAD, "m/z");
  if(de == NULL) return;
  de->Min = RFAmzMin[SelectedRFAboard];
  de->Max = RFAmzMax[SelectedRFAboard];
}

// Shared by the min and max set commands. The limits must stay within RFAmzLIMITlow to
// RFAmzLIMIThigh and the minimum must stay below the maximum.
static void RFAsetMZlimit(char *Module, char *value, bool isMax)
{
  String token;
  int    b;
  float  v;

  token = Module;
  if((b = RFAmodule2board(token.toInt())) == -1) return;
  token = value;
  v = token.toFloat();
  if(isnan(v) || (v < RFAmzLIMITlow) || (v > RFAmzLIMIThigh)) BADARG;
  if(isMax  && (v <= RFAmzMin[b])) BADARG;
  if(!isMax && (v >= RFAmzMax[b])) BADARG;
  if(isMax) RFAmzMax[b] = v;
  else      RFAmzMin[b] = v;
  if(b == SelectedRFAboard) RFAmzLimitsToUI();
  SendACK;
}

void RFAsetMZmin(char *Module, char *value) { RFAsetMZlimit(Module, value, false); }
void RFAsetMZmax(char *Module, char *value) { RFAsetMZlimit(Module, value, true); }

void RFAgetMZmin(int Module)
{
  int b;
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAmzMin[b]);
}

void RFAgetMZmax(int Module)
{
  int b;
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAmzMax[b]);
}

// Returns target M/Z value
void RFAgetMZ(int Module)
{
  int b;
  
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->mz);     
}

// sets resolution
void RFAsetRes(char *Module, char *value)
{
  String token;
  int    b,mod;
  float  v;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  v = token.toFloat();
  if((v < -10) || (v > 200))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;   
     return;
  }
  SendACK;
  RFAarray[b]->Res = v;  
  QUADupdate(b);
}

// Returns resolution
void RFAgetRes(int Module)
{
  int b;
  
  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->Res);   
}

// Called by the command processing code, this function performs an update of the resolving DC
// and the RF level. The hardware must be updated before this function returns.
void RFAupdateQUAD(int Module)
{
  int   b;
  float gc;
  
  if((b = RFAmodule2board(Module)) == -1) return;
  // This function will calculate and update the resolving DC level and the RF setpoint value.
  // The hardware is not updated by this call.
  QUADupdate(b);
  // Update the resolving DC now
  SetResolvingDC(b, RFAarray[b]->ResolvingDC, true);
  // Update the RF level setpoint now
  if(RFAarray[b]->Enabled) 
  {
    // Calculate the gain compensation factor based on the calibration frequency and the current operating
    // frequency.
    gc = RFAgainComp(b);

    SelectBoard(b);
    SelectRange(b, RFAarray[b]->SetPoint);
    setRFADAC(b, RFAdacSETPOINT,RFAarray[b]->SetPoint, gc);
  }
  SendACK;
}

// This function is called from the command processor. Four arguments are required and it is assumed
// they are located in the ring buffer.
//    module, RFA channel 1, or 2
//    m/z, m/z value to set the quad parameters
//    delta, delta to apply to resolving DC
//    dewell, time is mS to wait after setting the parameters before returning
// The function returns the sum of the values in the recorded vection form the previous call.
// The following functions are performed:
//  1.) Read the digitizer vector sum
//  2.) Calculate the quad parameters from the m/z
//  3.) Adjust the resolving DC using the delta
//  4.) Set the RF and DC levels
//  5.) Wait for dwell time
//  6.) Trigger the digitizer to start
//  7.) Return the previous vector sum read in step 1
// It is assumed that the digitizer has been configured when this function is called.
// Set the quadrupole to the requested m/z with the given resolving DC offset applied.
// Does not acquire and does not delay; the caller owns settling and acquisition.
//
// This is the shared per-point primitive. Both the host driven scan (RFAACQ) and the
// firmware resident scan call it, so the two scan paths cannot diverge.
//
// Note on ordering: QUADupdate() recalculates ResolvingDC from the m/z value, so the
// delta below is applied to the freshly computed value. The += reads as accumulation
// but is effectively "computed value plus delta" on every call.
//
// Timing: every call is timed with micros() in three parts (QUADupdate, the RF level, the resolving DC) and
// accumulated for GRFASPT. This is the firmware cost of changing the set point in every scan mode; it does not
// include the physical settling of the RF amplifier or the DC supplies after the DACs are written.
static uint32_t sptN, sptSumTot, sptMinTot, sptMaxTot, sptSumUpd, sptSumRF, sptSumDC;

void RFAsetScanPoint(int brd, float mz, float delta)
{
  uint32_t t0 = micros(), t1, t2;
  // Set mz and calculate parameters
  RFAarray[brd]->mz = mz;
  QUADupdate(brd);
  t1 = micros();
  // Update RF setpoint
  if(RFAarray[brd]->Enabled)
  {
    // Calculate the gain compensation factor based on the calibration frequency and the
    // current operating frequency.
    float gc = RFAgainComp(brd);

    SelectBoard(brd);
    SelectRange(brd, RFAarray[brd]->SetPoint);
    setRFADAC(brd, RFAdacSETPOINT,RFAarray[brd]->SetPoint, gc);
  }
  t2 = micros();
  // Update the resolving DC now
  RFAarray[brd]->ResolvingDC += delta;
  SetResolvingDC(brd, RFAarray[brd]->ResolvingDC, true);
  uint32_t t3 = micros(), tot = t3 - t0;
  if((sptN == 0) || (tot < sptMinTot)) sptMinTot = tot;
  if(tot > sptMaxTot) sptMaxTot = tot;
  sptN++;
  sptSumTot += tot;  sptSumUpd += t1 - t0;  sptSumRF += t2 - t1;  sptSumDC += t3 - t2;
}

void RFAresetSetPointTiming(int Module)
{
  if(RFAmodule2board(Module) == -1) return;
  sptN = sptSumTot = sptMinTot = sptMaxTot = sptSumUpd = sptSumRF = sptSumDC = 0;
  SendACKonly;
}

// Rev 3 only. Reads the DC supply module's 4 channel readback ADC (AD7994 at rbADDR on board
// rbBoard) through the same averaged, TWI locked AD7994 call calRFApoleSupplies uses, and reports
// raw counts and volts through the module's readback calibration. A diagnostic for the pole DAC
// lock up seen October 29, 2026. A raw count below 0 means the ADC did not answer.
void RFAgetPoleReadbacks(int Module)
{
  int b;
  static const char *names[4] = {"P1","P2","HV+","HV-"};

  if((b = RFAmodule2board(Module)) == -1) return;
  if(RFAarray[b]->Rev != 3) BADARG;
  SendACKonly;
  if(SerialMute) return;
  serial->print(RFAarray[b]->rbBoard); serial->print(",0x"); serial->print(RFAarray[b]->rbADDR, HEX);
  for(int i = 0; i < 4; i++)
  {
    SelectBoard(RFAarray[b]->rbBoard);
    int c = AD7994(RFAarray[b]->rbADDR, RFAarray[b]->ADCresDCCtrl[i].Chan, 4);
    serial->print(","); serial->print(names[i]); serial->print(",");
    serial->print(c); serial->print(",");
    serial->print(Counts2Value(c, &RFAarray[b]->ADCresDCCtrl[i]), 1);
  }
  serial->println();
  SelectBoard(SelectedRFAboard);
}

void RFAgetSetPointTiming(int Module)
{
  if(RFAmodule2board(Module) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  uint32_t n = (sptN > 0) ? sptN : 1;
  serial->print(sptN);          serial->print(",");
  serial->print(sptSumTot / n); serial->print(",");
  serial->print(sptMinTot);     serial->print(",");
  serial->print(sptMaxTot);     serial->print(",");
  serial->print(sptSumUpd / n); serial->print(",");
  serial->print(sptSumRF / n);  serial->print(",");
  serial->println(sptSumDC / n);
}

void RFAacquire(void)
{
  int   module,dwell,b;
  int   sum = 0;
  float mz,delta;

  while(true)
  {
    // Read and validate arguments
    if(!valueFromCommandLine(&module,1,2)) break;
    if(!valueFromCommandLine(&mz,RFAmzLIMITlow,RFAmzLIMIThigh)) break;
    if(!valueFromCommandLine(&delta,-10,10)) break;
    if(!valueFromCommandLine(&dwell,0,1000)) break;
    if((b = RFAmodule2board(module)) == -1) return;
    // Outside the programmable m/z limits: NAK, nothing is set or triggered
    if(!RFAmzInRange(b, mz)) BADARG;
    // Electrometer or QUADcount source (SQSSRC ELECT or COUNT). Same protocol as the ADC path: return the previous
    // point's sum (0 on the first call of a scan, -1 on a failure), set this point, wait the
    // dwell and trigger. SQSEINIT must have been sent to start the scan.
    if((QUADscanP[b] != NULL) && QUADsrcIsTWI(QUADscanP[b]->AcqSrc))
    {
      if(!QUADelectHostReady(b)) { SetErrorCode(ERR_QUADNOELECT); SendNAK; return; }
      SendACKonly;
      sum = QUADelectHostPrev(b);
      RFAsetScanPoint(b, mz, delta);
      if(dwell > 0) delay(dwell);
      QUADelectHostTrigger(b);
      serial->println(sum);
      return;
    }
    SendACKonly;
    // Read the digitizer vector sum. sum is preset to 0 because ADCfindSum leaves it
    // untouched when no vector has been recorded yet or the acquire timed out; the
    // first call of a scan always takes that path.
    #if defined(TestMode) && SimQUAD
    // Simulated module, see TestSim.cpp: the sum is the synthetic spectrum value latched when
    // the previous point was triggered
    if(ADCfindSum(&sum)) sum = RFAsimSum;
    #else
    ADCfindSum(&sum);
    #endif
    // Set the quadrupole for this point
    RFAsetScanPoint(b, mz, delta);
    // Wait for settings to stabalize
    if(dwell > 0) delay(dwell);
    // Trigger the ADC
    ADCrbTrigger();
    #if defined(TestMode) && SimQUAD
    RFAsimSum = SimQUADadcSum(b, ADCnumsamples);
    #endif
    // Output the last sum
    serial->println(sum);
    return;
  }
  BADARG;
}

void RFAsetGain(char *Module, char *value)
{
  String token;
  int    mod,b;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  if((token != "HIGH") && (token != "LOW"))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;
     return;
  }
  if(token == "HIGH") RFACPLDimage[b] |= 1<<RFAcpldRANGE;
  else RFACPLDimage[b] &= ~(1<<RFAcpldRANGE);
  SendACK;
}

void RFAreturnGain(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if((RFACPLDimage[b] & (1<<RFAcpldRANGE)) != 0) serial->println("HIGH");
  else serial->println("LOW");
}

void RFAreport(int module)
{
  int b;
  
  if((b = RFAmodule2board(module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  // Send all the RF amp parameters, on one comma separated line
  serial->print(RFAstates[b]->DCV); serial->print(",");  
  serial->print(RFAstates[b]->DCI); serial->print(",");  
  serial->print(RFAstates[b]->DCpower); serial->print(",");  
  serial->print(RFAstates[b]->Temp); serial->print(",");  
  serial->print(RFAstates[b]->RFV); serial->print(",");  
  serial->print(RFAstates[b]->RFI); serial->print(",");  
  serial->print(RFAstates[b]->RFpowerFWD); serial->print(",");  
  serial->print(RFAstates[b]->RFpowerREF); serial->print(",");  
  serial->println(RFAstates[b]->SWR);
}

void RFAsetENA(char *Module, char *value)
{
  String token;
  int    mod,b;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  if((token != "ON") && (token != "OFF"))
  {
     SetErrorCode(ERR_BADARG);
     SendNAK;
     return;
  }
  if(token == "ON") 
  {
    RFAarray[b]->Enabled = true;
//    MIPSconfigData.PowerEnable = true;
//    SetPowerSource();
  }
  else 
  {
    RFAarray[b]->Enabled = false;
//    MIPSconfigData.PowerEnable = false;
//    SetPowerSource();
  }
  SendACK;
}

void RFAgetENA(int Module)
{
  int    b;

  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if(RFAarray[b]->Enabled) serial->println("ON");
  else serial->println("OFF");
}

void RFAsetK(char *Module, char *value)
{
  String token;
  int    mod,b;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  if((token.toFloat() < 1.0) || (token.toFloat() > 10.0)) BADARG;
  RFAarray[b]->K = token.toFloat();
  QUADupdate(b);
  SendACK;
}

void RFAgetK(int Module)
{
  int    b;

  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->K,3);
}

void RFAsetDCBchan(int Module, int value)
{
  int    b;

  if((b = RFAmodule2board(Module)) == -1) return;
  if((value < 1) || (value > NumberOfDCChannels)) BADARG;
  // Pole 2 is value+1 and has to be on the same DC bias board, see RFAdcbPair
  int bd = DCbiasCH2Brd(value - 1);
  if((bd == -1) || ((((value - 1) & 0x07) + 1) >= DCbDarray[bd]->NumChannels)) BADARG;
  RFAarray[b]->DCBchan = value;
  SendACK;
}

void RFAgetDCBchan(int Module)
{
  int    b;

  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->DCBchan);
}

void RFsetDrvZero(char *Module, char *value)
{
  String token;
  int    mod,b;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  RFAarray[b]->DACchans[RFAdacDRIVE].b = token.toFloat() * RFAarray[b]->DACchans[RFAdacDRIVE].m;
  RFAupdate = true;
  SendACK;
}

void RFAsetAutoRange(char *Module, char *value)
{
  String token;
  int    mod,b;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  if(token == "TRUE") RFAarray[b]->AutoRangeEna = true;
  else if(token == "FALSE") RFAarray[b]->AutoRangeEna = false;
  else BADARG;
  SendACK;
}

void RFAgetAutoRange(int Module)
{
  int b;

  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if(RFAarray[b]->AutoRangeEna) serial->println("TRUE");
  else serial->println("FALSE");
}

void RFAsetFreqComp(char *Module, char *value)
{
  String token;
  int    mod,b;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = value;
  if(token == "TRUE") RFAarray[b]->EnableComp = true;
  else if(token == "FALSE") RFAarray[b]->EnableComp = false;
  else BADARG;
  SendACK;  
}

void RFAgetFreqComp(int Module)
{
  int b;

  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  if(RFAarray[b]->EnableComp) serial->println("TRUE");
  else serial->println("FALSE");
}

void RFAsetCalFreq(int Module, int Freq)
{
  int b;

  if((b = RFAmodule2board(Module)) == -1) return;
  RFAarray[b]->CalFrequency = Freq;
  SendACK;
}

void RFAgetCalFreq(int Module)
{
  int b;

  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  serial->println(RFAarray[b]->CalFrequency);
}

void RFAsetCompG(char *Module, char *Comp)
{
  String token;
  int    mod,b;

  token = Module;
  mod = token.toInt();
  if((b = RFAmodule2board(mod)) == -1) return;
  token = Comp;
  RFAarray[b]->FreqComp = token.toFloat();
  SendACK;  
  
}

void RFAgetCompG(int Module)
{
  int b;

  if((b = RFAmodule2board(Module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  serial->println(RFAarray[b]->FreqComp,4);
}

// RF amp QUAD Auto Tund function
// Set conditions to:
//  - Open loop mode
//  - Enable
//  - Drive level to 10%
// Procedure
//  - Adjust the frequency to reach the maximum pp voltage
//    - Scan from start to stop looking for peak
//    - Scan on each side of peak to fine tune
//  - Increase drive and minimize SWR, this step can be changed to maximizing voltage
//    using a flag set through the user interface
// This function does not block, called from the main loop (10 times a sec)
// Auto tune the quad tank circuit by sweeping frequency and tracking the peak RF level
// (and then SWR). The search is coarse-to-fine: TuneStep starts at quadATmaxStep and is
// divided by 10 after each peak is bracketed, until it reaches 500Hz or less.
//
// LIMITATION, high Q tanks. The coarse sweep samples on a grid of quadATmaxStep spacing
// starting from (quadATmaxF + quadATminF)/2. If the resonance bandwidth (f/Q) is smaller
// than that spacing, the peak can fall between grid points and never be seen; the tune
// then converges on whatever noise peak was highest, usually near the start frequency,
// and used to report success. For example a 703kHz resonance with the default 400k to
// 1500k range and 20kHz step is sampled at 710kHz and 690kHz, both well off peak at
// Q > 100.
//
// Mitigations, all settable from the host:
//   SRFATMINF / SRFATMAXF   narrow the search around the expected frequency
//   SRFATSTEP               reduce the coarse step
//   SRFATDLY                reduce the per step delay so a finer step stays affordable
//
// Tune time is roughly (range / step) * 2 * quadATstepDelay * 100mS for the coarse pass.
void quadAutoTune(int brd, bool report)
{
   static int         TuneStep;
   static float       Max, Current, Last;
   static int         FreqMax, Freq, StartFreq;
   static int         NumDown;
   static bool        skipFirst = false;
   static quadATstate state;
   static int         qdly = 0;

   if(qdly>0) {qdly--; return;}
   if(!quadTuneRequest && !quadTuning) return;
   if(quadTuneRequest)
   {
      RFAarray[brd]->Mode    = true;
      RFAarray[brd]->Drive   = 10;
      Freq = RFAarray[brd]->Freq = (quadATmaxF + quadATminF)/2;
      StartFreq = Freq;
      RFAarray[brd]->Enabled = true;
      TuneStep = quadATmaxStep;
      state = QUAD_AT_DWN;
      Last = Max = 0;
      quadTuneRequest = false;
      quadTuning = true;
      qdly = quadATstartDelay;
      skipFirst = true;
      DisplayMessage("Tune in process");
      return;
   }
   if(quadTuning)
   {
      // Read the RF level, sum the two phases
      Current = RFAstates[brd]->RFVPpp + RFAstates[brd]->RFVNpp;
      RFAstates[brd]->RFVPpp = RFAstates[brd]->RFVNpp = -1;
      if(quadATuseSWR)
      {
         if((state == QUAD_AT_UP_SWR) || (state == QUAD_AT_DWN_SWR)) Current = 100 - RFAstates[brd]->SWR;
      }
      if(skipFirst)
      {
         // Discard the first reading of a sweep without updating Max or changing the
         // frequency, then take another after a further settling delay. If the module
         // was already tuned and driving a high output, this first reading can still be
         // decaying; letting it set Max would peg FreqMax at the start frequency and
         // nothing measured later would beat it. Belt and braces with quadATstartDelay.
         skipFirst = false;
         Last = Current;
         qdly = quadATstepDelay;
         return;
      }
      switch (state)
      {
        case QUAD_AT_DWN:
        case QUAD_AT_DWN_SWR:
          if(Current > Max)
          {
            Max = Current;
            FreqMax = RFAarray[brd]->Freq;
          }
          if((Current <= (Last + 1)) && (TuneStep < quadATmaxStep)) NumDown++;
          else NumDown = 0;
          RFAarray[brd]->Freq -= TuneStep;
          if((NumDown >= QUAD_AT_MAX_DWN) || (RFAarray[brd]->Freq < quadATminF))
          {
            if(state == QUAD_AT_DWN_SWR) state = QUAD_AT_UP_SWR;
            else state = QUAD_AT_UP;
            RFAarray[brd]->Freq = Freq;
            NumDown = 0;
          }
          // NOTE: a second, unguarded "if(Current <= (Last + 1)) NumDown++;" used to
          // sit here. It had no (TuneStep < quadATmaxStep) guard, so during the fine
          // sweeps NumDown climbed by 2 per pass and the downward search gave up after
          // 3 declining steps instead of QUAD_AT_MAX_DWN (5), while the upward search
          // still used 5. That asymmetry biased the result high in frequency.
          qdly = (TuneStep <= 500) ? quadATfineDelay : quadATstepDelay;
          break;
       case QUAD_AT_UP:
       case QUAD_AT_UP_SWR:
          if(Current > Max)
          {
            Max = Current;
            FreqMax = RFAarray[brd]->Freq;
          }
          if((Current <= (Last + 1)) && (TuneStep < quadATmaxStep)) NumDown++;
          else NumDown = 0;
          if((Current == 0) && (Last == 0)) NumDown--;
          RFAarray[brd]->Freq += TuneStep;
          if((NumDown >= QUAD_AT_MAX_DWN) || (RFAarray[brd]->Freq > quadATmaxF))
          {
            // Here we have found the peak for this step size, this
            // process repeats until step size is 1KHz
            Freq = FreqMax;
            if(Freq < quadATminF) Freq = quadATminF;
            if(Freq > quadATmaxF) Freq = quadATmaxF;
            RFAarray[brd]->Freq = Freq;
            if(TuneStep <= 500)
            {
              // If here we found the frequecny peak
              if((state == QUAD_AT_UP_SWR) && (RFAarray[brd]->Drive == 10))
              {
                RFAarray[brd]->Drive = quadAThighP;
                state = QUAD_AT_UP;
              }
              if(state == QUAD_AT_UP)
              {
                Last = Max = 0;
                state = QUAD_AT_DWN_SWR;
                TuneStep = 500;
                qdly = quadATstartDelay;
                skipFirst = true;
                break;
              }
              quadTuning = false;
              // Sanity checks. Deliberately NOT gated on 'report': a tune that converged
              // on something other than the tank resonance is a failure, and a failure
              // indication must not be optional. Only SerialMute suppresses it.
              bool suspect = false;
              if((Freq <= quadATminF) || (Freq >= quadATmaxF)) suspect = true;
              if(((Freq - StartFreq) < quadATmaxStep) && ((StartFreq - Freq) < quadATmaxStep)) suspect = true;
              if(suspect)
              {
                DisplayMessage("Tune suspect!", 2000);
                if(!SerialMute)
                {
                  serial->print("WARNING: auto tune result is suspect, frequency = ");
                  serial->print(Freq);
                  serial->print(", peak metric = ");
                  serial->println(Max);
                  serial->println("         The tune stopped at a search range limit or within one coarse step");
                  serial->println("         of the start frequency, so the peak was probably never seen.");
                  serial->println("         If the module was already tuned and driving a high output, increase");
                  serial->println("         SRFATSTARTDLY so the RF level decays before the sweep begins.");
                  serial->println("         If the tank Q is high, narrow SRFATMINF/SRFATMAXF or reduce SRFATSTEP.");
                }
              }
              if(report && !SerialMute)
              {
                serial->print("Auto tune complete, frequency = ");
                serial->print(Freq);
                serial->print(", final peak metric = ");
                serial->println(Max);
              }
              DismissMessage();
              return;
            }
            else TuneStep /= 10;
            state = QUAD_AT_DWN;
            NumDown = 0;
          }
          qdly = (TuneStep <= 500) ? quadATfineDelay : quadATstepDelay;
          break;
       default:
          break;
      }
   }
   Last = Current;
}

void setQuadAT(int module)
{
  int b;

  if((b = RFAmodule2board(module)) == -1) return;
  quadTuneRequest = true;
  quadTuneBrd     = b;
  quadTuneReport  = false;
  SendACK;
}

void setQuadATR(int module)
{
  int b;

  if((b = RFAmodule2board(module)) == -1) return;
  quadTuneRequest = true;
  quadTuneBrd     = b;
  quadTuneReport  = true;
  SendACK;
}

// Rev 3 resolving DC module readbacks, called by RFA_loop for each board every pass. Reads the
// 4 channel AD7994 on the HV module (pole 1, pole 2, HV+, HV-), converts with the CALRFAPS
// calibration and filters lightly so the values follow a scan. The HV module can be on the
// other board select, so the board is switched for the read and switched back. A failed read
// clears RBok and keeps the last values; the get commands NAK while RBok is false.
#define RFArbFILTER 0.5

#ifdef TestMode
// Simulated module monitor values, called by RFA_loop in place of the AD7998 read, see TestSim.cpp.
// Open loop: the RF level is the drive level through the tank resonance. Closed loop: the level
// follows the setpoint, up to what 100% drive gives at this frequency. The values are filtered the
// same way as the real readbacks, including the -1 preset auto tune uses to restart the filter.
static void RFAsimMonitor(int brd)
{
  float vpp = 0, drive = 0;

  if(RFAarray[brd]->Enabled)
  {
    float maxv = SimQUADlevel(100.0, RFAarray[brd]->Freq);
    if(RFAarray[brd]->Mode) drive = RFAarray[brd]->Drive;
    else drive = (maxv > 0) ? 100.0 * fmin(RFAarray[brd]->SetPoint, maxv) / maxv : 0;
    vpp = SimQUADlevel(drive, RFAarray[brd]->Freq);
  }
  float p = vpp * (1.0 + SimNoise(0.002)) + fabs(SimNoise(0.5));
  float n = vpp * (1.0 + SimNoise(0.002)) + fabs(SimNoise(0.5));
  if(RFAstates[brd]->RFVPpp == -1) RFAstates[brd]->RFVPpp = p;
  else RFAstates[brd]->RFVPpp = Filter * p + (1-Filter) * RFAstates[brd]->RFVPpp;
  if(RFAstates[brd]->RFVNpp == -1) RFAstates[brd]->RFVNpp = n;
  else RFAstates[brd]->RFVNpp = Filter * n + (1-Filter) * RFAstates[brd]->RFVNpp;
  // 24 V supply, 1 W idle when enabled plus 60 W at 4000 Vp-p, rising with the square of the level
  float rfp = RFAarray[brd]->Enabled ? 48.0 * (vpp / 4000.0) * (vpp / 4000.0) : 0;   // RF out, 80% efficient
  float pwr = RFAarray[brd]->Enabled ? 1.0 + rfp / 0.8 : 0;
  pwr *= 1.0 + SimNoise(0.005);
  RFAstates[brd]->DCV = Filter * (24.0 + SimNoise(0.05)) + (1-Filter) * RFAstates[brd]->DCV;
  RFAstates[brd]->DCI = Filter * (pwr / 24.0) + (1-Filter) * RFAstates[brd]->DCI;
  RFAstates[brd]->Temp = Filter * (30.0 + 0.3 * pwr) + (1-Filter) * RFAstates[brd]->Temp;
  RFAstates[brd]->DCpower = RFAstates[brd]->DCV * RFAstates[brd]->DCI;
  // RF output into a 50 ohm load: RFV * RFI is the forward power, the SWR sets the reflected power
  // (rfp has no noise added, so it can never go below zero and give sqrt a NaN that the filters would keep)
  RFAstates[brd]->RFV = Filter * sqrt(rfp * 50.0) + (1-Filter) * RFAstates[brd]->RFV;
  RFAstates[brd]->RFI = Filter * sqrt(rfp / 50.0) + (1-Filter) * RFAstates[brd]->RFI;
  float swr = RFAarray[brd]->Enabled ? SimQUADswr(RFAarray[brd]->Freq) : 0;
  RFAstates[brd]->SWR = Filter * swr + (1-Filter) * RFAstates[brd]->SWR;
  float T = (swr > 1.0) ? (swr - 1.0) / (swr + 1.0) : 0;
  RFAstates[brd]->RFpowerFWD = RFAstates[brd]->RFV * RFAstates[brd]->RFI;
  RFAstates[brd]->RFpowerREF = RFAstates[brd]->RFpowerFWD * T * T;
}
#endif

static void RFArev3Readbacks(int brd)
{
  uint16_t vals[4];
  float    v[4];

  if(RFAarray[brd]->Rev != 3) return;
  #ifdef TestMode
  // Simulated module, see TestSim.cpp. The poles follow the 18 bit DAC settings (RFAupdatePoles),
  // limited to the HV supplies, which are +/-600 V while the DC bias supply is on (SDCPWR,ON).
  {
    bool  hvOn = (digitalRead(PWR_ON) == LOW);
    float hv   = hvOn ? 600.0 : 0.0;
    float bias = RFAarray[brd]->PoleBias;
    float rdc  = ResolvingDCenable ? RFAarray[brd]->ResolvingDC : 0;
    if(!RFAarray[brd]->Enabled) bias = rdc = 0;
    float p1 = constrain(rdc + bias, -hv, hv);
    float p2 = constrain(-rdc + bias, -hv, hv);
    v[DCmonP1]  = p1 + SimNoise(0.2);
    v[DCmonP2]  = p2 + SimNoise(0.2);
    v[DCmonHVP] =  hv + SimNoise(0.5);
    v[DCmonHVN] = -hv + SimNoise(0.5);
    (void)vals;
  }
  #else
  SelectBoard(RFAarray[brd]->rbBoard);
  int stat = AD7994(RFAarray[brd]->rbADDR, vals);
  SelectBoard(brd);
  if(stat != 0)
  {
    RFAstates[brd]->RBok = false;
    return;
  }
  for(int i = 0; i < 4; i++) v[i] = Counts2Value(vals[RFAarray[brd]->ADCresDCCtrl[i].Chan & 3], &RFAarray[brd]->ADCresDCCtrl[i]);
  #endif
  if(!RFAstates[brd]->RBok)
  {
    // First good read, no history to filter against
    RFAstates[brd]->PoleV[0] = v[DCmonP1];
    RFAstates[brd]->PoleV[1] = v[DCmonP2];
    RFAstates[brd]->HVP      = v[DCmonHVP];
    RFAstates[brd]->HVN      = v[DCmonHVN];
    RFAstates[brd]->RBok     = true;
    return;
  }
  RFAstates[brd]->PoleV[0] = RFArbFILTER * v[DCmonP1]  + (1 - RFArbFILTER) * RFAstates[brd]->PoleV[0];
  RFAstates[brd]->PoleV[1] = RFArbFILTER * v[DCmonP2]  + (1 - RFArbFILTER) * RFAstates[brd]->PoleV[1];
  RFAstates[brd]->HVP      = RFArbFILTER * v[DCmonHVP] + (1 - RFArbFILTER) * RFAstates[brd]->HVP;
  RFAstates[brd]->HVN      = RFArbFILTER * v[DCmonHVN] + (1 - RFArbFILTER) * RFAstates[brd]->HVN;
}

// Board index for a Rev 3 readback command, or -1 with the NAK sent
static int RFArev3Board(int module)
{
  int b;

  if((b = RFAmodule2board(module)) == -1) return -1;
  if(RFAarray[b]->Rev != 3)
  {
    SetErrorCode(ERR_BRDNOTSUPPORT);
    SendNAK;
    return -1;
  }
  return b;
}

// GRFAPV,module,pole returns the pole 1 or pole 2 voltage. Rev 3 reports its on board readback
// ADC. Rev 1/2 report the DC bias channel readbacks the DC bias loop already keeps, pole 1 is
// DCBchan and pole 2 is DCBchan+1, NAK if DCBchan does not name a valid channel pair.
void RFAgetPoleV(int module, int pole)
{
  int b;

  if((b = RFAmodule2board(module)) == -1) return;
  if((pole < 1) || (pole > 2)) BADARG;
  if(RFAarray[b]->Rev == 3)
  {
    if(!RFAstates[b]->RBok) ERR(ERR_RFARBFAIL);
    SendACKonly;
    if(!SerialMute) serial->println(RFAstates[b]->PoleV[pole-1],1);
    return;
  }
  int bd, firstch;
  if(!RFAdcbPair(b, &bd, &firstch)) ERR(ERR_INVALIDCHAN);
  SendACKonly;
  if(!SerialMute) serial->println(DCbiasStates[bd]->Readbacks[firstch + pole - 1],1);
}

// GRFAHV,module,POS|NEG returns the HV+ or HV- supply voltage on Rev 3. Rev 1/2 have no supply
// readback, they return ON or OFF from the DC bias supply enable line (both rails). The pin is
// read directly, not through IsPowerON, which counts down MonitorDelay on every call.
void RFAgetHV(char *Module, char *rail)
{
  int    b;
  float  v;
  String token = Module;

  if((b = RFAmodule2board(token.toInt())) == -1) return;
  token = rail;
  if((token != "POS") && (token != "NEG")) BADARG;
  if(RFAarray[b]->Rev != 3)
  {
    SendACKonly;
    if(!SerialMute) serial->println(digitalRead(PWR_ON) == LOW ? "ON" : "OFF");
    return;
  }
  if(token == "POS") v = RFAstates[b]->HVP;
  else v = RFAstates[b]->HVN;
  if(!RFAstates[b]->RBok) ERR(ERR_RFARBFAIL);
  SendACKonly;
  if(!SerialMute) serial->println(v,1);
}

// The readback ADC address and board select are set by SRFAREV3, which also resets every
// calibration, so these allow them to be changed on their own. 7 bit TWI address.
void RFAsetRBadr(int module, int adr)
{
  int b;

  if((b = RFArev3Board(module)) == -1) return;
  if((adr < 8) || (adr > 119)) BADARG;
  RFAarray[b]->rbADDR = adr;
  RFAstates[b]->RBok = false;
  SendACK;
}

void RFAgetRBadr(int module)
{
  int b;

  if((b = RFArev3Board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->rbADDR);
}

void RFAsetRBbrd(int module, int brd)
{
  int b;

  if((b = RFArev3Board(module)) == -1) return;
  if((brd < 0) || (brd > 1)) BADARG;
  RFAarray[b]->rbBoard = brd;
  RFAstates[b]->RBok = false;
  SendACK;
}

void RFAgetRBbrd(int module)
{
  int b;

  if((b = RFArev3Board(module)) == -1) return;
  SendACKonly;
  if(!SerialMute) serial->println(RFAarray[b]->rbBoard);
}

// RRFAREV3,module: diagnostic report of the Rev 3 resolving DC settings and one raw read of the
// readback ADC (the same 4 channel read the loop uses), counts are 16 bit (12 bit << 4)
void RFAreportRev3(int module)
{
  int      b;
  uint16_t vals[4];
  const char *names[4] = {"Pole 1","Pole 2","HV+   ","HV-   "};

  if((b = RFArev3Board(module)) == -1) return;
  SendACKonly;
  if(SerialMute) return;
  serial->print("Readback ADC address "); serial->print(RFAarray[b]->rbADDR);
  serial->print(", board "); serial->println(RFAarray[b]->rbBoard);
  SelectBoard(RFAarray[b]->rbBoard);
  int stat = AD7994(RFAarray[b]->rbADDR, vals);
  SelectBoard(b);
  for(int i = 0; i < 4; i++)
  {
    serial->print(names[i]); serial->print(" ADC chan "); serial->print(RFAarray[b]->ADCresDCCtrl[i].Chan);
    serial->print(" m "); serial->print(RFAarray[b]->ADCresDCCtrl[i].m,4);
    serial->print(" b "); serial->print(RFAarray[b]->ADCresDCCtrl[i].b,2);
    serial->print(", raw ADC input "); serial->print(i+1); serial->print(" = ");
    if(stat == 0) serial->println(vals[i]); else serial->println("read failed");
  }
  for(int i = 0; i < 2; i++)
  {
    serial->print("Pole "); serial->print(i+1); serial->print(" DAC m "); serial->print(RFAarray[b]->DACresDCCtrl[i].m,4);
    serial->print(" b "); serial->println(RFAarray[b]->DACresDCCtrl[i].b,2);
  }
}

// Set RFA board to revision 3 and configure DAC and ADC gains accordingly
void setRFArev3(int module)
{
  int b;

  if((b = RFAmodule2board(module)) == -1) return;
  RFAarray[b]->Rev = 3;
  // Set drive and setpoint DAC gains
  RFAarray[b]->DACchans[0].m = 2600;
  RFAarray[b]->DACchans[0].b = 0;
  RFAarray[b]->DACchans[1].m = 13.88;
  RFAarray[b]->DACchans[1].b = 0;
  // Set low range DAC gains
  RFAarray[b]->DACchansLR.m = 13.88;
  RFAarray[b]->DACchansLR.b = 0;
  // Set initial DC pole bias gains and addresses
  RFAarray[b]->rbBoard = b;   // Assume board addresses equals this module
  RFAarray[b]->rbADDR = 0x20;   // AD7994 on the HV module, 0x23 is another module's device
  // 18 bit pole DAC gains
  RFAarray[b]->DACresDCCtrl[0].m = RFAarray[b]->DACresDCCtrl[1].m = -219;
  RFAarray[b]->DACresDCCtrl[0].b = RFAarray[b]->DACresDCCtrl[1].b = 132016;
  // 12 bit ADC pole supply readbacks
  RFAarray[b]->ADCresDCCtrl[0].m = RFAarray[b]->ADCresDCCtrl[1].m = 50;
  RFAarray[b]->ADCresDCCtrl[0].b = RFAarray[b]->ADCresDCCtrl[1].b = 32000;
  // Positive HV readback
  RFAarray[b]->ADCresDCCtrl[DCmonHVP].m = 100;
  RFAarray[b]->ADCresDCCtrl[DCmonHVP].b = 0;
  // Negative HV readback
  RFAarray[b]->ADCresDCCtrl[DCmonHVN].m = -100;
  RFAarray[b]->ADCresDCCtrl[DCmonHVN].b = 65535;
  for(int i=0;i<4;i++) RFAarray[b]->ADCresDCCtrl[i].Chan = i;
  SendACK;
}

// CALRFAPS,module calibrates the Rev 3 pole supplies: each pole DAC and its readback, then the
// HV+ and HV- supply readbacks. The operator measures each voltage with a meter and enters it.
//   Poles: each pole is set to about +300 V and then -300 V (with the SRFAREV3 default DAC
//          calibration), the two points span the +/-600 V range evenly so neither half is
//          extrapolated. The other pole is left where it was.
//   Supplies: read with the HV supply on, then off. Let the supply discharge and settle before
//          entering the off reading, the ADC is read when the value is entered.
// Entering the same voltage twice, or a readback ADC that does not respond, aborts with a NAK and
// leaves the calibration unchanged for that step. The supply is restored to its entry state.
// The calibration is in RAM, save it with SAVEM,RFA.
#define CALRFAPS_PT1  66300     // About +300 V with the default DAC calibration (m -219, b 132016)
#define CALRFAPS_PT2  197700    // About -300 V
#define CALRFAPS_MINDV 10.0     // Minimum difference between the two entered voltages

// Read a readback ADC channel for CALRFAPS, -1 if it does not respond
static int calRFAreadADC(int b, int chan)
{
  SelectBoard(RFAarray[b]->rbBoard);
  int v = AD7994(RFAarray[b]->rbADDR, RFAarray[b]->ADCresDCCtrl[chan].Chan, 20);
  SelectBoard(b);
  return v;
}

static void calRFAexit(int b, bool hvWasOn, int err)
{
  digitalWrite(PWR_ON, hvWasOn ? LOW : HIGH);
  // Force the loop to resync the poles; the DACs were left at the calibration values.
  RFAupdate = true;
  RFAstates[b]->RBok = false;
  if(err == 0)
  {
    serial->println("Calibration done, it is in RAM, save with SAVEM,RFA");
    SendACK;
    return;
  }
  serial->println("Calibration aborted");
  SetErrorCode(err);
  SendNAK;
}

void calRFApoleSupplies(int module)
{
  int b;

  if((b = RFAmodule2board(module)) == -1) return;
  if(RFAarray[b]->Rev != 3) BADARG;
  // Capture the supply state so it can be restored on exit
  bool hvWasOn = (digitalRead(PWR_ON) == LOW);
  // Turn on the HV power supply
  digitalWrite(PWR_ON,LOW);
  for(int i=0;i<2;i++)
  {
    int cs = (i == 0) ? RFAcpldCS_P1 : RFAcpldCS_P2;
    SelectBoard(b);
    serial->print("Calibrating Pole "); serial->println(i+1);
    // First point, about +300 V
    Set_18bitDAC(b, cs, CALRFAPS_PT1);
    float V1 = UserInputFloat("Enter measured pole voltage : ", NULL);
    int Vadc1 = calRFAreadADC(b, i);
    // Second point, about -300 V
    Set_18bitDAC(b, cs, CALRFAPS_PT2);
    float V2 = UserInputFloat("Enter measured pole voltage : ", NULL);
    int Vadc2 = calRFAreadADC(b, i);
    if((Vadc1 == -1) || (Vadc2 == -1)) { calRFAexit(b, hvWasOn, ERR_RFARBFAIL); return; }
    if(fabs(V2 - V1) < CALRFAPS_MINDV) { calRFAexit(b, hvWasOn, ERR_BADARG); return; }
    // Generate calibration parameters
    // count = value * m + b
    RFAarray[b]->ADCresDCCtrl[i].m = (Vadc2 - Vadc1) / (V2 - V1);
    RFAarray[b]->ADCresDCCtrl[i].b = Vadc2 - V2 * RFAarray[b]->ADCresDCCtrl[i].m;
    serial->print("ADC m = "); serial->print(RFAarray[b]->ADCresDCCtrl[i].m);
    serial->print(" b = "); serial->println(RFAarray[b]->ADCresDCCtrl[i].b);

    RFAarray[b]->DACresDCCtrl[i].m = (CALRFAPS_PT2 - CALRFAPS_PT1) / (V2 - V1);
    RFAarray[b]->DACresDCCtrl[i].b = CALRFAPS_PT2 - V2 * RFAarray[b]->DACresDCCtrl[i].m;
    serial->print("DAC m = "); serial->print(RFAarray[b]->DACresDCCtrl[i].m);
    serial->print(" b = "); serial->println(RFAarray[b]->DACresDCCtrl[i].b);

    // Park the pole at 0 V with the new calibration
    SelectBoard(b);
    Set_18bitDAC(b, cs, RFAarray[b]->DACresDCCtrl[i].b);
  }
  // Cal HV supply readbacks
  // .. Read power on voltages
  float VP1 = UserInputFloat("Enter measured HV+ voltage : ", NULL);
  int VP1adc = calRFAreadADC(b, DCmonHVP);
  float VN1 = UserInputFloat("Enter measured HV- voltage : ", NULL);
  int VN1adc = calRFAreadADC(b, DCmonHVN);
  // .. Read power off voltages
  digitalWrite(PWR_ON,HIGH);
  serial->println("HV supply is off, let it discharge and settle before entering the readings");
  float VP2 = UserInputFloat("Enter measured HV+ voltage : ", NULL);
  int VP2adc = calRFAreadADC(b, DCmonHVP);
  float VN2 = UserInputFloat("Enter measured HV- voltage : ", NULL);
  int VN2adc = calRFAreadADC(b, DCmonHVN);
  if((VP1adc == -1) || (VN1adc == -1) || (VP2adc == -1) || (VN2adc == -1)) { calRFAexit(b, hvWasOn, ERR_RFARBFAIL); return; }
  if((fabs(VP1 - VP2) < CALRFAPS_MINDV) || (fabs(VN1 - VN2) < CALRFAPS_MINDV)) { calRFAexit(b, hvWasOn, ERR_BADARG); return; }
  // Calculate the calibration parameters
  RFAarray[b]->ADCresDCCtrl[DCmonHVP].m = (VP1adc - VP2adc) / (VP1 - VP2);
  RFAarray[b]->ADCresDCCtrl[DCmonHVP].b = VP2adc - VP2 * RFAarray[b]->ADCresDCCtrl[DCmonHVP].m;
  serial->print("HV+ ADC m = "); serial->print(RFAarray[b]->ADCresDCCtrl[DCmonHVP].m);
  serial->print(" b = "); serial->println(RFAarray[b]->ADCresDCCtrl[DCmonHVP].b);

  RFAarray[b]->ADCresDCCtrl[DCmonHVN].m = (VN1adc - VN2adc) / (VN1 - VN2);
  RFAarray[b]->ADCresDCCtrl[DCmonHVN].b = VN2adc - VN2 * RFAarray[b]->ADCresDCCtrl[DCmonHVN].m;
  serial->print("HV- ADC m = "); serial->print(RFAarray[b]->ADCresDCCtrl[DCmonHVN].m);
  serial->print(" b = "); serial->println(RFAarray[b]->ADCresDCCtrl[DCmonHVN].b);
  // Restore the supply to its entry state. The procedure turns it off to read the
  // power-off points.
  calRFAexit(b, hvWasOn, 0);
}