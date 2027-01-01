#include <Arduino.h>
#include <Thread.h>
#include <ThreadController.h>
#include "Variants.h"
#include "TestSim.h"
#include "ClockGenerator.h"

extern ThreadController control;
extern bool ButtonPressed;
extern bool ButtonRotated;
extern int  encValue;
//
// RFdriver
//
// This file supports the RF driver board on the MIPS system. Each RF driver drives 2 high Q
// heads. Up to MAXRF (4) RF driver boards are supported, so a fully loaded system can drive
// 8 high Q heads.
//
// Each drive channel has independent RF frequency and drive level controls. This driver monitors
// the RF head voltage and current and calculates total power. Limits can be programmed by the
// user to limit power and also limit drive level.
//
// Auto tune and re-tune features are present to help setup and adjustments as system warms up.
//
// Two module models are supported and they can be mixed in one system:
//
//  Model 1 - The original RF driver. MIPS does all the work: the clock generator is programmed
//            over TWI, the drive level is set with a MIPS PWM output, and the RF+/RF- and drive
//            V/I monitors are read through the module's ADC. All the closed loop control, auto
//            tune, gating and arc detection logic lives in MIPS. Serviced by
//            RFdriver_loop_model1() and RFcontrol().
//  Model 2 - A smart module with its own processor. MIPS only exchanges setpoints and readbacks
//            with it over TWI using the TWI_RF_* command set, and the module runs its own
//            control loop, auto tune and gating. Detected in RFdriver_init() by a TWItest at
//            RFdrvCMDadd(EEPROM address) and flagged in RFdriverModel2[]. Serviced by
//            RFdriver_loop_model2().
//
// Board indexing and extended addressing
//
// A board index is 0 thru MAXRF-1 and it is NOT the same thing as the MIPS board select line.
// The board select line is derived from the index with (index & 1), so index 0 and 2 both live
// on select A and index 1 and 3 both live on select B. Modules sharing a select line are
// distinguished by their EEPROM/TWI address.
//
//  Model 1 - Limited to indexes 0 and 1, one module per select line. RFdriver_init() rejects a
//            second model 1 module on an already populated select line.
//  Model 2 - Supports extended addressing. When a second model 2 module is found on a select
//            line that is already populated, RFdriver_init() bumps the index by 2, giving
//            indexes 2 and 3. This is how a system gets more than 4 RF channels.
//
// Consequences to be aware of when touching this file:
//
//  1.) rfddarray[] can be sparse. With two model 2 modules both on select A the populated
//      indexes are 0 and 2 while 1 and 3 are NULL. Never assume index 1 exists, and never
//      loop boards 0..1 and dereference RFDDarray[] without a NULL test.
//  2.) Channel number and board index are not interchangeable. Always map with
//      BoardFromSelectedChannel(), which skips the NULL entries. It returns -1 when the
//      channel is not populated, so test the result before using it as an index. Note that it
//      takes an int8_t, so passing a larger value silently truncates.
//  3.) Anything indexed by board index must be dimensioned MAXRF, not 2. DIh[], RFstate[] and
//      RFrb[] are board indexed. RFpVpps[], RFnVpps[] and Powers[] are still [2][2] and are
//      only safe because model 1 boards can never land above index 1.
//  4.) Anything indexed by channel must be dimensioned MAXRF*2, not 4. RFqueuedValues[] and
//      the RFreportAll() loop are channel indexed.
//
// The RF heads are driven with a square wave and this RF drive controls the supply voltage to the driving
// FET(s) in the RF head. This adjusts the maximum RF voltage. The RF driver supports two modes of operation.
// open loop and voltage controlled output level.
//
// The RF driver rev level sets the behavior of the RF voltage level readbacks:
//  Rev 0 and Rev 1 = Linear readout using the data structures cal mx+b parameters.
//  Rev 2 = Used for the eiceman project and this rev will only display the RF+ output. this
//          readout is corrected for the acvite level sensors. This rev also changes the control loop
//          to respond faster.
//  Rev 3 = Convert to engineering units for the Linear tech level sensors, 5th order correction.
//  Rev 4 = Used for the RFcoilDriver board. This board has only one channel and used a AD7994 ADC.
//          Used for the eiceman project. Suports only one board.
//  Rev 5 = Used piecewise linear lookup table calibration
//  Rev 6 = Same as rev 4 except displays both RF+ and RF- channels. This is used for the fragmentor
//          with phase and anti-phase outputs.

// PLL is not stable below 250,000Hz
#define MinFreq    400000
#define MaxFreq    5100000
#define TuneMinFreq 400000     // Auto tune and retune never go below this, in any build

// RFdrvLowFreq (compile option, off by default): the older (model 1) RF drivers can be set from
// 400 kHz down to about 157 kHz. The CY22393's PLL cannot run that low (its minimum is about
// 100 MHz and the output divider is at most 127), so below RFpllMinFreq the channel's clocks take the
// 20 MHz crystal directly through the output divider, Fout = 20 MHz / D, D = 51 to 127. Only those
// fixed frequencies exist (about 2 kHz apart at 200 kHz, 8 kHz at 390 kHz); a setting is moved to
// one of them (RFlowFreqQuantize). At and above RFpllMinFreq nothing changes. Auto tune keeps its
// range (TuneMinFreq), retune is refused below it. Model 2 RF drivers keep MinFreq, they set their
// own clock. See the TODO "RF driver clock" notes.
#ifdef RFdrvLowFreq
#define RFrefFreq     20000000     // The crystal, as SetRef in RFdriver_init
#define RFpllMinFreq  400000       // Below this the crystal clock is used
#define RFlowMinFreq  (RFrefFreq / 127)
#define RFadjMinFreq  RFlowMinFreq
#else
#define RFadjMinFreq  MinFreq
#endif

extern bool NormalStartup;
extern Menu MainMenu;

// Forward declarations for functions used in static initializers
void SelectChannel(void);
void SetNextRFPage(void);
void SetFirstRFPage(void);
void RFmodeChange(void);
void RFgateChange(void);
void RFat(void);
void RFart(void);
void SaveRFdriverSettings(void);
void RestoreRFdriverSettings(void);
void RestoreRFdriverSettings(bool NoDisplay);
void RFdriver_loop(void);
void AddMainMenuEntry(MenuEntry *me);

#define  PWMFS  4095          // Full scale PWM output value
// Filter time constant is:
// TC in seconds = 1/(sample rate is samples per sec * filter value) * 2 * pi
#define  Filter 0.05         // Strong filter coefficient

//MIPS Threads
Thread RFdriverThread  = Thread();

RFdriverData  *rfddarray[MAXRF] = {NULL,NULL,NULL,NULL};
bool RFdriverModel2[MAXRF] = {false,false,false,false};  // Set to true in init if a model 2 RFdriver module is detected

#define RFDD RFDDarray[SelectedRFBoard]

int  NumberOfRFChannels = 0;
int  Channel = 1;            // User selected channel
int  SelectedRFChan = 0;     // Active channel
int  SelectedRFBoard = 0;    // Active board, 0 or 1 = A or B
float MaxRFVoltage = 0;      // This value is set to the highest RF output voltage
RFchannelData RFCD;          // Holds the selected channel's data
ADCcontrolRF *adcRFcontrol[2] = {NULL,NULL};

// These arrays hold the monitor values, array indexes are board,channel. These are scanned
// in the loop and filtered. These values are both displayed and also used for control
// and limit testing.
// Variables used for model 1 RFdriver boards
float RFpVpps[2][2];
float RFnVpps[2][2];
float Powers[2][2];
// Bariables used for model 2 RFdriver boards
RFDRVstate   *RFstate[4][2] = {NULL,NULL,NULL,NULL,NULL,NULL,NULL,NULL};
RFreadBacks  *RFrb[4][2]    = {NULL,NULL,NULL,NULL,NULL,NULL,NULL,NULL};
// These are the actively displayed values
float RFpVpp;
float RFnVpp;
float Power;

// Auto tune parameters
bool TuneRequest     = false;
bool RetuneRequest   = false;
bool Tuning          = false;
bool Tuning2         = false;
bool TuneReport      = false;
bool TuneAbort       = false;
bool TuneRFfullRange = false;
int  TuningChannel   = 0;
int  TuneRFChan;
int  TuneRFBoard;

// Tune states
#define TUNE_SCAN_DOWN 1
#define TUNE_SCAN_UP 2

#define MaxNumDown 5
#define MAXSTEP    100000

// Arc detection parameters
int   RFarcCH = 0;
float RFarcDrv = 0;
float RFarcV = 0;

bool  RFgatingOff = false;
// DIh is indexed by board, and with extended addressing (model 2 modules) the board
// index can be 0 thru MAXRF-1, not just 0/1. This array must be MAXRF deep or
// RFdriver_init will write past its end and corrupt the globals that follow it.
DIhandler *DIh[MAXRF][2];
// Only used by model 1 boards, these always land at board index 0 or 1.
void (*GateTriggerISRs[2][2])(void) = {RF_A1_ISR, RF_A2_ISR, RF_B1_ISR, RF_B2_ISR};
float gatedDrive[4] = {0,0,0,0};

DialogBoxEntry RFdriverDialogEntriesPage1[] = {
  {" RF channel", 0, 1, D_INT, 1, 2, 1, 21, false, "%2d", &Channel, NULL, SelectChannel},
  {" Freq, Hz"  , 0, 2, D_INT, RFadjMinFreq, MaxFreq, 1000, 16, false, "%7d", &RFCD.Freq, NULL, NULL},
  {" Drive %"   , 0, 3, D_FLOAT, 0, 100, 0.1, 18, false, "%5.1f", &RFCD.DriveLevel, NULL, NULL},
  {" Vout Vpp"  , 0, 3, D_OFF, 0, 5000, 1, 18, false, "%5.0f", &RFCD.Setpoint, NULL, NULL},
  {" RF+ Vpp"   , 0, 5, D_FLOAT, 0, 1000, 0.1, 18, true, "%5.0f", &RFpVpp, NULL, NULL},
  {" RF- Vpp"   , 0, 6, D_FLOAT, 0, 1000, 0.1, 18, true, "%5.0f", &RFnVpp, NULL, NULL},
  {" Power, W"  , 0, 7, D_FLOAT, 0, 1000, 0.1, 18, true, "%5.1f", &Power, NULL, NULL},
  {" Next page" , 0, 9, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, SetNextRFPage, NULL},
  {" Return to main menu", 0, 10, D_MENU, 0, 0, 0, 0, false, NULL, &MainMenu, NULL, NULL},
  {NULL},
};

const char *ModeList     = "MANUAL,AUTO";
char RFmode[8]     = "MANUAL";
char RFgateDI[5]   = "NA";
char RFgateTrig[5] = "NA";

DialogBoxEntry RFdriverDialogEntriesPage2[] = {
  {" Drive limit, %", 0, 1, D_FLOAT, 0, 100, 1, 18, false, "%5.1f", &RFCD.MaxDrive, NULL, NULL},
  {" Power limit, W", 0, 2, D_FLOAT, 0, 50, 1, 18, false, "%5.1f", &RFCD.MaxPower, NULL, NULL},
  {" Mode"          , 0, 3, D_LIST, 0, 0, 7, 16, false, ModeList, RFmode, NULL, RFmodeChange},
  {" Gate input"    , 0, 4, D_LIST, 0, 0, 5, 18, false, DIlist, RFgateDI, NULL, RFgateChange},
  {" Gate level"    , 0, 5, D_LIST, 0, 0, 5, 18, false, DILlist, RFgateTrig, NULL, RFgateChange},
  {" Auto tune"     , 0, 6, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, RFat, NULL},
  {" Auto retune"   , 0, 7, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, RFart, NULL},
  {" Save settings" , 0, 8, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, SaveRFdriverSettings, NULL},
  {" Restore settings", 0, 9, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, RestoreRFdriverSettings, NULL},
  {" First page"         , 0,10, D_FUNCTION, 0, 0, 0, 0, false, NULL, NULL, SetFirstRFPage, NULL},
  {" Return to main menu", 0, 11, D_MENU, 0, 0, 0, 0, false, NULL, &MainMenu, NULL, NULL},
  {NULL},
};

// change orgin to 3,7
DialogBox RFdriverDialog = {
  {"RF driver parameters", ILI9340_BLACK, ILI9340_WHITE, 2, 0, 0, 300, 220, B_DOUBLE, 12},
  M_SCROLLING, 0,0,false, RFdriverDialogEntriesPage1
};

MenuEntry MERFdriverMonitor = {" RF driver module", M_DIALOG, 0, 0, 0, NULL, &RFdriverDialog, NULL, NULL};

uint8_t RFdrvCMDadd(uint8_t addr)
{
  if((addr & 0x20) == 0) return(addr | 0x20);
  return(addr | 0x18);
}

// Called from the UI to enable auto tune, only works in manual mode
void RFat(void)
{
  if(RFCD.RFmode != RF_MANUAL) return;
  int brd = BoardFromSelectedChannel(SelectedRFChan);
  if(brd == -1) return;
  if(RFdriverModel2[brd])
  {
    // Send command to RF driver to auto tune and pop up the tune box and set tuning flag.
    // The RFdriver loop to poll RF driver card and dismiss message when tuning has finished.
    // When tuniing is finished we need to read the frequency from the RF driver module.
    Tuning2 = true;
    TuningChannel = SelectedRFChan;
    TWIsetByte(RFdrvCMDadd(RFDDarray[SelectedRFBoard]->EEPROMadr), SelectedRFBoard, TWI_RF_SET_CHAN, (SelectedRFChan & 1) +1);
    TWIcmd(RFdrvCMDadd(RFDDarray[SelectedRFBoard]->EEPROMadr), SelectedRFBoard, TWI_RF_SET_ATUNE);
    DisplayMessage("Tune in process");
  }
  else
  {
    TuneRFChan = SelectedRFChan;
    TuneRequest = true;  
  }
}

// Called from the UI to enable auto retune, only works in manual mode
void RFart(void)
{
  if(RFCD.RFmode != RF_MANUAL) return;
  int brd = BoardFromSelectedChannel(SelectedRFChan);
  if(brd == -1) return;
  #ifdef RFdrvLowFreq
  // Retune steps 1 kHz at a time and ends clamped to TuneMinFreq, it cannot work below it
  if(RFDDarray[brd]->RFCD[SelectedRFChan & 1].Freq < TuneMinFreq)
  {
    DisplayMessage("Retune needs 400kHz+", 2000);
    return;
  }
  #endif
  if(RFdriverModel2[brd])
  {
    // Send command to RF driver to auto retune and pop up the tune box and set tuning flag
    // The RFdriver loop to poll RF driver card and dismiss message when tuning has finished
    // When tuniing is finished we need to read the frequency from the RF driver module.
    Tuning2 = true;
    TuningChannel = SelectedRFChan;
    TWIsetByte(RFdrvCMDadd(RFDDarray[SelectedRFBoard]->EEPROMadr), SelectedRFBoard, TWI_RF_SET_CHAN, (SelectedRFChan & 1) +1);
    TWIcmd(RFdrvCMDadd(RFDDarray[SelectedRFBoard]->EEPROMadr), SelectedRFBoard, TWI_RF_SET_RTUNE);
    DisplayMessage("Retune in process");
  }
  else
  {
    TuneRFChan = SelectedRFChan;
    RetuneRequest = true;  
  }
}

void RFmodeChange(void)
{
  String mode;

  mode = RFmode;
  if (mode == "MANUAL")
  {
    RFCD.RFmode = RF_MANUAL;
    RFdriverDialogEntriesPage1[2].Type = D_FLOAT;
    RFdriverDialogEntriesPage1[3].Type = D_OFF;
  }
  else if (mode == "AUTO")
  {
    // If RFmode just changed to auto then set the voltage setpoint to the current value
    if(RFCD.RFmode != RF_AUTO)
    {
        RFCD.Setpoint = (RFpVpps[SelectedRFBoard][SelectedRFChan & 1] + RFnVpps[SelectedRFBoard][SelectedRFChan & 1]) / 2;
    }
    RFCD.RFmode = RF_AUTO;
    RFdriverDialogEntriesPage1[2].Type = D_OFF;
    RFdriverDialogEntriesPage1[3].Type = D_FLOAT;
  }
  if(ActiveDialog == &RFdriverDialog) ActiveDialog->Changed = true;
}

void RFgateChange(void)
{
  String trig;

  int brd = BoardFromSelectedChannel(SelectedRFChan);
  if(brd == -1) return;
  if(RFdriverModel2[brd]) return;

  RFDD->RFgateDI[SelectedRFChan & 1] = RFgateDI[0];
  if (RFDD->RFgateDI[SelectedRFChan & 1] == 'N') RFDD->RFgateDI[SelectedRFChan & 1] = 0;
  trig = RFgateTrig;
  if (trig == "NA") RFDD->RFgateTrig[SelectedRFChan & 1] = -1;
  else if (trig == "BOTH") RFDD->RFgateTrig[SelectedRFChan & 1] = CHANGE;
  else if (trig == "HIGH") RFDD->RFgateTrig[SelectedRFChan & 1] = HIGH;
  else if (trig == "LOW") RFDD->RFgateTrig[SelectedRFChan & 1] = LOW;
  else if (trig == "POS") RFDD->RFgateTrig[SelectedRFChan & 1] = RISING;
  else if (trig == "NEG") RFDD->RFgateTrig[SelectedRFChan & 1] = FALLING;
}

void SetNextRFPage(void)
{
  RFdriverDialog.Entry = RFdriverDialogEntriesPage2;
  RFdriverDialog.Selected = 0;
  RFdriverDialog.State = M_SCROLLING;
  DialogBoxDisplay(&RFdriverDialog);
}

void SetFirstRFPage(void)
{
  RFdriverDialog.Entry = RFdriverDialogEntriesPage1;
  RFdriverDialog.Selected = 0;
  RFdriverDialog.State = M_SCROLLING;
  DialogBoxDisplay(&RFdriverDialog);
}

// Write the current board parameters to the EEPROM on the RFdriver board.
void SaveRFdriverSettings(void)
{
  SelectedRFBoard = BoardFromSelectedChannel(SelectedRFChan);
  SelectBoard(SelectedRFBoard);
  RFDD->Size = sizeof(RFdriverData);
  if (WriteEEPROM(RFDD, RFDD->EEPROMadr, 0, sizeof(RFdriverData)) == 0)
  {
    DisplayMessage("Parameters Saved!", 2000);
  }
  else DisplayMessage("Unable to Save!", 2000);
}

// Restore the parameters from the EEPROM on the RFdriver board. Read the EEPROM and make sure the board name
// matches what is expected, only load if its correct.
void RestoreRFdriverSettings(void)
{
  RestoreRFdriverSettings(false);
}

void RestoreRFdriverSettings(bool NoDisplay)
{
  RFdriverData rfdd;

  SelectedRFBoard = BoardFromSelectedChannel(SelectedRFChan);
  SelectBoard(SelectedRFBoard);
  if (ReadEEPROM(&rfdd, RFDD->EEPROMadr, 0, sizeof(RFdriverData)) == 0)
  {
    if (strcmp(rfdd.Name, RFDD->Name) == 0)
    {
      // Here if the name matches so copy the data to the operating data structure
      //if(rfdd.Size != sizeof(RFdriverData)) rfdd.Size = sizeof(RFdriverData);
      rfdd.EEPROMadr = RFDD->EEPROMadr;
      memcpy(RFDD, &rfdd, rfdd.Size);
      RFDD->Size = sizeof(RFdriverData);
      RFCD = RFDD->RFCD[SelectedRFChan & 1];
      if (!NoDisplay) DisplayMessage("Parameters Restored!", 2000);
      SelectChannel();
    }
    else if (!NoDisplay) DisplayMessage("Corrupted EEPROM data!", 2000);
  }
  else if (!NoDisplay) DisplayMessage("Unable to Restore!", 2000);
}

// This function uses the selected channel to determine the board number, 0 or 1.
// SC the selected channel range is 0 through MAXRF-1
// Returns -1 if error condition is detected
int8_t BoardFromSelectedChannel(int8_t SC)
{
  for(int brd=0;brd<MAXRF;brd++)
  {
    if(rfddarray[brd] != NULL)
    {
      if(SC < 2) return(brd);
      SC -= 2;
    }
  }
  return(-1);
}

// Called after the user selects a channel
void SelectChannel(void)
{
  SelectedRFChan = Channel - 1;
  SelectedRFBoard = BoardFromSelectedChannel(SelectedRFChan);
  RFCD = RFDD->RFCD[(Channel - 1) & 1];
  SelectBoard(SelectedRFBoard);
  if(RFdriverModel2[SelectedRFBoard])
  {
    // Turn off the gate menu options
    RFdriverDialogEntriesPage2[3].Type = D_OFF;
    RFdriverDialogEntriesPage2[4].Type = D_OFF;
    // Set the power limit
    RFdriverData2 *rfd = (RFdriverData2 *)RFDD;
    RFdriverDialogEntriesPage2[1].Max = rfd->PowerLimit;
  }
  else
  {
    // Turn on the gate menu options
    RFdriverDialogEntriesPage2[3].Type = D_LIST;
    RFdriverDialogEntriesPage2[4].Type = D_LIST;
    RFgateDI[0] = RFDD->RFgateDI[SelectedRFChan & 1];
    RFgateDI[1] = 0;
    if (RFgateDI[0] == 0) strcpy(RFgateDI, "NA");
    if (RFDD->RFgateTrig[SelectedRFChan & 1] == -1) strcpy(RFgateTrig, "NA");
    else if (RFDD->RFgateTrig[SelectedRFChan & 1] == CHANGE) strcpy(RFgateTrig, "BOTH");
    else if (RFDD->RFgateTrig[SelectedRFChan & 1] == HIGH) strcpy(RFgateTrig, "HIGH");
    else if (RFDD->RFgateTrig[SelectedRFChan & 1] == LOW) strcpy(RFgateTrig, "LOW");
    else if (RFDD->RFgateTrig[SelectedRFChan & 1] == RISING) strcpy(RFgateTrig, "POS");
    else if (RFDD->RFgateTrig[SelectedRFChan & 1] == FALLING) strcpy(RFgateTrig, "NEG");
    // Set the power limit
    RFdriverDialogEntriesPage2[1].Max = RFDD->PowerLimit;
  }
  if (RFCD.RFmode == RF_MANUAL) strcpy(RFmode, "MANUAL");
  else strcpy(RFmode, "AUTO");
  RFmodeChange();
  RFgateChange();
  // If rev 2 then do not display the RF- channel
  if((RFDD->Rev == 2) || (RFDD->Rev == 4)) RFdriverDialogEntriesPage1[5].Type = D_OFF;
  else RFdriverDialogEntriesPage1[5].Type = D_FLOAT;
  // Update the display
  if (ActiveDialog == &RFdriverDialog) DialogBoxDisplay(&RFdriverDialog);
}

// The following two functions support setting the RF drive or level from the pulse
// sequence generator. UpdateRFdrive saves the requested setting and ProcessRFdrive
// applies the requested value.
// One queue entry per RF channel in the system, MAXRF boards x 2 channels. This
// covers the extended addressing case where a system can have 8 RF channels. The
// initializer list length must match MAXRF*2, a queued value of -1 means "nothing
// pending" so the array cannot be left zero filled.
float RFqueuedValues[MAXRF*2] = {-1,-1,-1,-1,-1,-1,-1,-1};
void UpdateRFdrive(int chan, float value)
{
  if((chan >= 0) && (chan < MAXRF*2)) RFqueuedValues[chan] = value;
}
void ProcessRFdrive(void)
{
  for(int chan=0; chan<MAXRF*2; chan++)
  {
     if(RFqueuedValues[chan] < 0) continue;
     int b = BoardFromSelectedChannel(chan);
     // Channel is queued but not populated in this system, discard the request. Without
     // this test b is -1 and RFDDarray[b] is a wild pointer.
     if(b < 0)
     {
       RFqueuedValues[chan] = -1;
       continue;
     }
     // The queued value is interpreted using the channel's mode. In AUTO mode it is a RF
     // output voltage setpoint and the control loop takes it from there. In MANUAL mode it
     // is a drive level in percent and it is applied directly.
     if(RFDDarray[b]->RFCD[chan & 1].RFmode == RF_AUTO) RFDDarray[b]->RFCD[chan & 1].Setpoint = RFqueuedValues[chan];
     else
     {
        if(RFdriverModel2[b])
        {
          // Not yet implemented
        }
        else
        {
          if(RFqueuedValues[chan] > RFDDarray[b]->RFCD[chan & 1].MaxDrive) RFqueuedValues[chan] = RFDDarray[b]->RFCD[chan & 1].MaxDrive;
          RFDDarray[b]->RFCD[chan & 1].DriveLevel = RFqueuedValues[chan];
          analogWrite(RFDDarray[b]->RFCD[chan & 1].PWMchan, (RFDDarray[b]->RFCD[chan & 1].DriveLevel * PWMFS) / 100);
        }
     }
     RFqueuedValues[chan] = -1;
  }
}

// This function is called at powerup to initiaize the RF driver.
// The board parameter (0 or 1) defines the board select parameter where this card was found.
// Up to two boards are supported. Board A, or 0, is always called first.
// If only one board is installed it can be board 0 or 1.
#ifdef RFdrvLowFreq
// The frequency the low frequency mode produces for a setting of freq, the channel's clock being at
// last (-1 if not set yet). At or above RFpllMinFreq the PLL is used and freq is kept, div = 0.
// Below it only 20 MHz / D exists: the nearest D, but at least one step from last in the direction
// of the change, so the front panel knob (1 kHz a click) moves every click instead of sticking on
// one divider. D = 50 is 400 kHz, which goes back to the PLL.
static int RFlowFreqQuantize(int freq, int last, int *div)
{
  *div = 0;
  if(freq >= RFpllMinFreq) return freq;
  int d = (RFrefFreq + freq / 2) / freq;
  if((last > 0) && (freq != last))
  {
    int dl = (RFrefFreq + last / 2) / last;          // last's divider, about 50 or less if on the PLL
    if((freq < last) && (d <= dl)) d = dl + 1;
    if((freq > last) && (d >= dl)) d = dl - 1;
  }
  if(d > 127) d = 127;
  if(d <= RFrefFreq / RFpllMinFreq) return RFpllMinFreq;
  *div = d;
  return RFrefFreq / d;
}

// Sets the clock of channel ch (0 = PLL2, clocks A and C; 1 = PLL3, clocks B and D) of model 1 board
// brd to its Freq setting, moving the setting to the frequency actually produced. last is the
// frequency the clock was at, -1 if none. Returns 0, or the TWI error.
static int RFsetClock(int brd, int ch, int last)
{
  int div;
  RFdriverData *rfd = RFDDarray[brd];

  rfd->RFCD[ch].Freq = RFlowFreqQuantize(rfd->RFCD[ch].Freq, last, &div);
  if(div > 0) return SetRefClock(rfd->CLOCKadr, ch == 0 ? 2 : 3, div, brd);
  UsePLLclock(ch == 0 ? 2 : 3, brd);
  if(ch == 0) return SetPLL2freq(rfd->CLOCKadr, rfd->RFCD[0].Freq, brd);
  return SetPLL3freq(rfd->CLOCKadr, rfd->RFCD[1].Freq, brd);
}
#endif

void RFdriver_init(int8_t Board, int8_t addr)
{
  DialogBox *sd;
  
  // Determine if this is a model 2 module connected via TWI
  if(TWItest(RFdrvCMDadd(addr)))
  {
    if(rfddarray[Board] != NULL) Board += 2;
    RFdriverModel2[Board] = true;
    // Allocate the RFdriver structures
    rfddarray[Board]  = new RFdriverData;
    RFstate[Board][0] = new RFDRVstate;
    RFstate[Board][1] = new RFDRVstate;
    RFstate[Board][0]->update = false;
    RFrb[Board][0]    = new RFreadBacks;
    RFrb[Board][1]    = new RFreadBacks;
    // Init the name so the restore will pass
    strcpy(rfddarray[Board]->Name,"RFdriver");
    // Turn off the gate menu options
    RFdriverDialogEntriesPage2[3].Type = D_OFF;
    RFdriverDialogEntriesPage2[4].Type = D_OFF;
  }
  else
  {
    // Model 1 module, this is the orginal configuration and only 2 modules are supported.
    if(rfddarray[Board] != NULL) return;  // Exit if in use
    RFdriverModel2[Board] = false;
    rfddarray[Board] = new RFdriverData;
    // Init the structure
    if(Board == 0) *rfddarray[Board] = RFDD_A_Rev_1;
    if(Board == 1) *rfddarray[Board] = RFDD_B_Rev_1;
    // Turn off the gate menu options
    RFdriverDialogEntriesPage2[3].Type = D_LIST;
    RFdriverDialogEntriesPage2[4].Type = D_LIST;
  }
  // Create the digital input gate objects
  DIh[Board][0] = new DIhandler;
  DIh[Board][1] = new DIhandler;
  // Set active board to board being inited
  SelectedRFBoard = Board;
  SelectBoard(Board);
  // If normal startup load the EEPROM parameters from the RF driver card.
  sd = ActiveDialog;
  ActiveDialog = NULL;
  Channel = NumberOfRFChannels + 1;
  SelectedRFChan = Channel - 1;
  //serial->println(addr);
  RFDDarray[Board]->EEPROMadr = addr;
  //serial->println(RFDDarray[Board]->EEPROMadr);
  if (NormalStartup)
  {
    RestoreRFdriverSettings(true);
  }
  if(RFdriverModel2[Board] == false)
  {
    // Init the clock generator and set the frequencies
    SetRef(20000000);
    CY_Init(RFDD->CLOCKadr,Board);
    #ifdef RFdrvLowFreq
    RFsetClock(Board, 0, -1);
    RFsetClock(Board, 1, -1);
    #else
    SetPLL2freq(RFDD->CLOCKadr, RFDD->RFCD[0].Freq,Board);
    SetPLL3freq(RFDD->CLOCKadr, RFDD->RFCD[1].Freq,Board);
    #endif
    // Setup the PWM outputs and set levels
    analogWriteResolution(12);
    SelectedRFBoard = Board;
    pinMode(RFDD->RFCD[0].PWMchan, OUTPUT);
    analogWrite(RFDD->RFCD[0].PWMchan, 0);
    pinMode(RFDD->RFCD[1].PWMchan, OUTPUT);
    analogWrite(RFDD->RFCD[1].PWMchan, 0);
  }
  // Define the initial selected channel as 0 and setup
  Channel = 1;
  SelectChannel();
  ActiveDialog = sd;
  // Setup the menu if this is the very first call to this init function
  if (NumberOfRFChannels == 0)
  {
    AddMainMenuEntry(&MERFdriverMonitor);
    if (ActiveDialog == NULL) DialogBoxDisplay(&RFdriverDialog);
    // Configure Threads
    RFdriverThread.setName("RFdriver");
    RFdriverThread.onRun(RFdriver_loop);
    RFdriverThread.setInterval(100);
    // Add threads to the controller
    control.add(&RFdriverThread);
  }
  if((RFDDarray[Board]->Rev == 4) || (RFDDarray[Board]->Rev == 6))
  {
    RFDD->RFCD[0].RFpADCchan.Chan = 2;
    RFDD->RFCD[0].RFnADCchan.Chan = 3;
    NumberOfRFChannels++;
  }
  else NumberOfRFChannels += 2;  // Always add two channels for each board
  // Set the maximum number of channels in the selection menu
  RFdriverDialogEntriesPage1[0].Max = NumberOfRFChannels;
}

// This function checks the power limits and performs control functions.
// This function is only valid for model 1 drivers. Model 1 boards can only ever land at
// board index 0 or 1, hence the loop limit of 2, but neither slot is guaranteed to hold a
// model 1 board:
//  - The slot can be empty. A single model 1 board can be jumpered to select B, and a model 1
//    board on select A pushes a model 2 module to index 2, leaving index 1 NULL.
//  - The slot can hold a model 2 board in a mixed system. RFpVpps[], RFnVpps[] and Powers[]
//    are only written by RFdriver_loop_model1() and stay 0 for a model 2 board, so running
//    the control loop on one would ramp its drive to MaxDrive against a measured RF of 0.
// So test both conditions before touching a slot.
void RFcontrol(void)
{
  int board, chan;
  float es,g;

  // Check the power and reduce the drive level if power is over its limit
  for (board = 0; board < 2; board++)
  {
    if(rfddarray[board] == NULL) continue;
    if(RFdriverModel2[board]) continue;
    for (chan = 0; chan < 2; chan++)
    {
      if (Powers[board][chan] > RFDDarray[board]->RFCD[chan].MaxPower) RFDDarray[board]->RFCD[chan].DriveLevel -= 0.1;
      if (RFDDarray[board]->RFCD[chan].DriveLevel < 0) RFDDarray[board]->RFCD[chan].DriveLevel = 0;
      // Only process if  this channel is not gated off
      if(!DIh[board][chan]->test(RFDDarray[board]->RFgateTrig[chan])) continue;
      if ((SelectedRFBoard == board) && ((SelectedRFChan & 1) == chan))
      {
        RFCD.DriveLevel = RFDDarray[board]->RFCD[chan].DriveLevel;
      }
      // If we are in auto mode (closed loop control) then adjust drive as needed to maintain Vpp
      if (RFDDarray[board]->RFCD[chan].RFmode == RF_AUTO)
      {
        if(((RFpVpps[board][chan] + RFnVpps[board][chan]) / 2) > RFDDarray[board]->RFCD[chan].Setpoint) es = ((RFpVpps[board][chan] + RFnVpps[board][chan]) / 2) / RFDDarray[board]->RFCD[chan].Setpoint;
        if(((RFpVpps[board][chan] + RFnVpps[board][chan]) / 2) < RFDDarray[board]->RFCD[chan].Setpoint) es = RFDDarray[board]->RFCD[chan].Setpoint / ((RFpVpps[board][chan] + RFnVpps[board][chan]) / 2);
        es = abs(RFDDarray[board]->RFCD[chan].Setpoint - ((RFpVpps[board][chan] + RFnVpps[board][chan]) / 2));
        g = es * 0.05;
        if (((RFpVpps[board][chan] + RFnVpps[board][chan]) / 2) > RFDDarray[board]->RFCD[chan].Setpoint) RFDDarray[board]->RFCD[chan].DriveLevel -= 0.08 * g;
        else RFDDarray[board]->RFCD[chan].DriveLevel += 0.08 * g;
        RFDDarray[board]->RFCD[chan].DriveLevel = (float)((int)(RFDDarray[board]->RFCD[chan].DriveLevel * 100)) / 100.0;        
        if (RFDDarray[board]->RFCD[chan].DriveLevel < 0) RFDDarray[board]->RFCD[chan].DriveLevel = 0;
        if (RFDDarray[board]->RFCD[chan].DriveLevel > RFDDarray[board]->RFCD[chan].MaxDrive) RFDDarray[board]->RFCD[chan].DriveLevel = RFDDarray[board]->RFCD[chan].MaxDrive;
        if ((SelectedRFBoard == board) && ((SelectedRFChan & 1) == chan))
        {
          RFCD.DriveLevel = RFDDarray[board]->RFCD[chan].DriveLevel;
        }
      }
    }
  }
}

// Auto tune algorithm, procedure is as follows:
// 1.) Set power tp 10%
// 2.) Set frequency to 1MHz
// 3.) Go down in frequency in 100KHz steps and record amplitude, stop when 5 steps in a row are all decreasing
// 4.) Go up in frequency from 1MHzin 100KHz steps and record amplitude, stop when 5 steps in a row are all decreasing
// 5.) Use the peak found in steps 3 and 4 and sweep in 10K steps using the same procedure in 3 and 4
// 6.) Use the peak found in step 5 and sweep in 1K steps using the same procedure in 3 and 4
// 7.) Done!
//
// Called from the main processing loop, this function does not block, uses a state machine to perform thge logic
// States
//  TUNE_SCAN_DOWN
//  TUNE_SCAN_UP
// Only valid for model 1 drivers
void RFdriver_tune(void)
{
   static int    TuneStep = 100000, TuneState;
   static float  Max, Current, Last;
   static int    FreqMax, Freq;
   static int    NumDown,Nth;

   if(TuneRequest)
   {
     TuneAbort = false;
     ButtonPressed = false;
     TuneRFBoard = BoardFromSelectedChannel(TuneRFChan); 
     // Set freq to 1MHz
     RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq = 1000000;
     // Set drive to 10%
     RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].DriveLevel = 10;
     Tuning = true;
     TuneStep = MAXSTEP;
     Freq = 1000000;
     Last = Max = 0;
     NumDown = -MaxNumDown;
     TuneRequest = false;
     TuneState = TUNE_SCAN_DOWN;
     Nth = 20;
     DisplayMessage("Tune in process");
     return;
   }
   if(RetuneRequest)
   {
     TuneAbort = false;
     ButtonPressed = false;
     TuneRFBoard = BoardFromSelectedChannel(TuneRFChan); 
     // Set freq to current
     Freq = RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq;
     Tuning = true;
     TuneStep = 1000;
     Last = Max = 0;
     NumDown = 0;
     RetuneRequest = false;
     TuneState = TUNE_SCAN_DOWN;
     Nth = 20;
     DisplayMessage("Retune in process");
     return;
   }
   if(!Tuning) return;
   // Here if the system is tuning
   if((TuneAbort) || (ButtonPressed))
   {
      TuneAbort = false;
      ButtonPressed = false;
      Tuning = false;
      DismissMessage();
      if(TuneReport && !SerialMute)
      {
        serial->print("Auto tune aborted, channel = ");
        serial->println(TuneRFChan + 1);
      }
      TuneReport = false;
      return;    
   }
   if(--Nth > 0) return;
   Nth = 20;
   Current = RFpVpps[TuneRFBoard][TuneRFChan & 1] + RFnVpps[TuneRFBoard][TuneRFChan & 1];
   TuneRFBoard = BoardFromSelectedChannel(TuneRFChan);
   switch (TuneState)
   {
     case TUNE_SCAN_DOWN:
        if(Current <= (Last + 1)) NumDown++;
        else 
        {
          NumDown = 0;
          if(TuneStep == MAXSTEP) NumDown = -MaxNumDown;
        }
        RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq -= TuneStep;
        if((NumDown >= MaxNumDown) || (RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq < TuneMinFreq))
        {
          TuneState = TUNE_SCAN_UP;
          RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq = Freq;
          NumDown = 0;
          if(TuneStep == MAXSTEP) NumDown = -MaxNumDown;
        }
        if(Current > Max)  // Move this code here to force tune system to not use the limit value
        {
          Max = Current;
          FreqMax = RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq;
        }
        if(Current <= (Last + 1)) NumDown++;
        break;
     case TUNE_SCAN_UP:
        if(Current > Max)
        {
          Max = Current;
          FreqMax = RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq;
        }
        if(Current <= (Last + 1)) NumDown++;
        else 
        {
          NumDown = 0;
          if(TuneStep == MAXSTEP) NumDown = -MaxNumDown;
        }
        if((Current == 0) && (Last == 0)) NumDown--;
        if((TuneRFfullRange) && (TuneStep == MAXSTEP)) NumDown = 0;
        RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq += TuneStep;
        if((NumDown >= MaxNumDown) || (RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq > MaxFreq))
        {
          // Here we have found the peak for this step size, this
          // process repeats until step size is 1KHz
          Freq = FreqMax;
          if(Freq < TuneMinFreq) Freq = TuneMinFreq;
          if(Freq > MaxFreq) Freq = MaxFreq;
          RFDDarray[TuneRFBoard]->RFCD[TuneRFChan & 1].Freq = Freq;
          if(TuneStep == 1000)
          {
            // If here we are done!
            Tuning = false;
            DismissMessage();
            if(TuneReport && !SerialMute)
            {
              serial->print("Auto tune complete, channel = ");
              serial->print(TuneRFChan + 1);
              serial->print(", frequency = ");
              serial->println(Freq);
            }
            TuneReport = false;
            return;
          }
          else 
          {
            if(TuneStep == MAXSTEP) TuneStep = 10000;
            else TuneStep /= 10;
          }
          TuneState = TUNE_SCAN_DOWN;
          NumDown = 0;
        }
        break;
     default:
        break;
   }
   Last = Current;
}

float RFdriverCounts2Volts(int Rev, int ADCcounts, ADCchan *adcchan)
{
   float Pv=0;
   int   brd;
   
   if(Rev == 3)
   {
      // Convert to engineering units for the Linear tech level sensors, 5th order correction.
      // y = -62.27195 + 2.06452*x - 0.025363*x^2 + 0.000161919*x^3 - 3.873611e-7*x^4 + 3.255975e-10*x^5
      Pv = Counts2Value(ADCcounts, adcchan);
      Pv = 3.255975e-10 * pow(Pv,5) - 3.873611e-7 * pow(Pv,4) + 0.000161919 * pow(Pv,3) - 0.025363 * pow(Pv,2) + 2.06452 * Pv - 62.27195;
   }
   else if((Rev == 2) || (Rev == 4) || (Rev == 6))
   {
     // This rev supports linear operation for high voltage, up to 4000Vp-p, this is equations is for the RF level detector circuit.
     // Rev 2 also displays only the RF+ output. Used on the Eiceman project
     Pv = Counts2Value(ADCcounts, adcchan);
     // This code attempts to correct for nonlinear performance near 0
     float Zc = (float)Counts2Value(0, adcchan) / 0.8;
     if(Pv <= Zc) Pv = Pv - (Zc - Pv) * 4.0;   
   }
   else if(Rev <= 1)
   {
     // This is a linear calibration using the data structure parameters
     Pv = Counts2Value(ADCcounts, adcchan);
   }  
   else if(Rev == 5)
   {
     // Find the RF channel number and phase, then return the lookup value
     for(int i=0; i<NumberOfRFChannels; i++)
     {
       brd = BoardFromSelectedChannel(i);
       if(&RFDDarray[brd]->RFCD[i & 1].RFpADCchan == adcchan) return PWLlookup(i+1,0,ADCcounts);
       if(&RFDDarray[brd]->RFCD[i & 1].RFnADCchan == adcchan) return PWLlookup(i+1,1,ADCcounts);
     }
   }
   return Pv; 
}

// This function is called by the main loop every 100 millisec
void RFdriver_loop_model1(void)
{
  int i,j,iStat=0;
  uint16_t ADCvals[8];
  float V, I, Pv=0, Nv=0;
  static int LastFreq[2][2] = { -1, -1, -1, -1};

  RFdriver_tune();
  // Process ADC control settings
  for(i=0;i<2;i++)
  {
    if(adcRFcontrol[i] != NULL)
    {
      if(adcRFcontrol[i]->enable)
      {
        int b = BoardFromSelectedChannel(i);
        if(RFDDarray[b]->RFCD[i].RFmode == RF_MANUAL)
        {
          RFDDarray[b]->RFCD[i].DriveLevel = 10.0 * adcRFcontrol[i]->gain * analogRead(i);
          if(RFDDarray[b]->RFCD[i].DriveLevel > RFDDarray[b]->RFCD[i].MaxDrive) RFDDarray[b]->RFCD[i].DriveLevel = RFDDarray[b]->RFCD[i].MaxDrive;
        }
        else
        {
          RFDDarray[b]->RFCD[i].Setpoint = 100.0 * adcRFcontrol[i]->gain * analogRead(i);
        }
      }
    }
  }
  // Update the clock generator and set the frequencies for
  // all boards that are present in system. Only update if the freq
  // has actually changed.
  // This logic lowers the drive level to 0 then waits a couple milli seconds
  // before changing the frequency and then resets the drive level. This prevents the noise from
  // causing the PLL to lock up.

  for (i = 0; i < NumberOfRFChannels; i++)
  {
    SelectedRFBoard = BoardFromSelectedChannel(i);
    if(RFdriverModel2[SelectedRFBoard]) continue;
    SelectBoard(SelectedRFBoard);
    if (LastFreq[SelectedRFBoard][i & 1] != RFDD->RFCD[i & 1].Freq)
    {
      // Only apply the new frequency if we are not gated off or bypassed
      if ((DIh[SelectedRFBoard][i & 1]->test(RFDDarray[SelectedRFBoard]->RFgateTrig[i & 1])) || RFgatingOff)
      {
        // Lower drive level to 0 then delay
        analogWrite(RFDD->RFCD[i & 1].PWMchan, 0);
        if((i & 1) == 0)
        {
          //AtomicBlock< Atomic_RestoreState > a_Block;
          AcquireTWI();
          #ifdef RFdrvLowFreq
          for (j = 0; j < 5; j++) if (RFsetClock(SelectedRFBoard, 0, LastFreq[SelectedRFBoard][0]) == 0) break;
          #else
          for (j = 0; j < 5; j++) if (SetPLL2freq(RFDD->CLOCKadr, RFDD->RFCD[i & 1].Freq, SelectedRFBoard) == 0) break;      
          #endif
          ReleaseTWI();  
        }
        else
        {
          //AtomicBlock< Atomic_RestoreState > a_Block;
          AcquireTWI();
          #ifdef RFdrvLowFreq
          for (j = 0; j < 5; j++) if (RFsetClock(SelectedRFBoard, 1, LastFreq[SelectedRFBoard][1]) == 0) break;
          #else
          for (j = 0; j < 5; j++) if (SetPLL3freq(RFDD->CLOCKadr, RFDD->RFCD[i & 1].Freq, SelectedRFBoard) == 0) break;   
          #endif
          ReleaseTWI();               
        }
        LastFreq[SelectedRFBoard][i & 1] = RFDD->RFCD[i & 1].Freq;
        // Reset drive level
        analogWrite(RFDD->RFCD[i & 1].PWMchan, (RFDD->RFCD[i & 1].DriveLevel * PWMFS) / 100);
      }
    }    
  }

  // Update the PWM outputs and set levels
  for (i = 0; i < NumberOfRFChannels; i++)
  {
    SelectedRFBoard = BoardFromSelectedChannel(i);
    if(RFdriverModel2[SelectedRFBoard]) continue;
    if ((DIh[SelectedRFBoard][i & 1]->test(RFDDarray[SelectedRFBoard]->RFgateTrig[i & 1])) || RFgatingOff)
    {
      analogWrite(RFDD->RFCD[i & 1].PWMchan, (RFDD->RFCD[i & 1].DriveLevel * PWMFS) / 100);
    }
    else analogWrite(RFDD->RFCD[i & 1].PWMchan, (gatedDrive[i] * PWMFS) / 100);
  }
  // Check and update the RF gate controls
  for (i = 0; i < NumberOfRFChannels; i++)
  {
    SelectedRFBoard = BoardFromSelectedChannel(i);
    if(RFdriverModel2[SelectedRFBoard]) continue;
    if ((RFDD->RFgateDI[i & 1] != DIh[SelectedRFBoard][i & 1]->di) || (RFDD->RFgateTrig[i & 1] != DIh[SelectedRFBoard][i & 1]->mode))
    {
      DIh[SelectedRFBoard][i & 1]->detach();
      DIh[SelectedRFBoard][i & 1]->attached(RFDD->RFgateDI[i & 1], CHANGE, GateTriggerISRs[SelectedRFBoard][i & 1]);
      // Call the ISR to process the change
      GateTriggerISRs[SelectedRFBoard][i & 1]();
    }
  }
  // Read all the voltage monitors and caculate all the RF head power, 7mS
  for (i = 0; i < NumberOfRFChannels; i++)
  {
    // Select board and read parameters
    SelectedRFBoard = BoardFromSelectedChannel(i);
    if(RFdriverModel2[SelectedRFBoard]) continue;
    SelectBoard(SelectedRFBoard);
    // Read the ADC monitor values for the selected channels.
    ValueChange = false;
    if ((i == 0) || (i == 2))   // Only read the board's ADC when first indexed
    {
      if((RFDD->Rev == 4) || (RFDD->Rev == 6)) iStat = AD7994(RFDD->ADCadr, ADCvals);
      else iStat = AD7998(RFDD->ADCadr, ADCvals);
      //serial->println(ADCvals[7]);
      if((iStat != 0) || (ValueChange))
      {
        i++;
        continue;
      }
    }
    if(iStat != 0) continue;
    if ((DIh[SelectedRFBoard][i & 1]->test(RFDDarray[SelectedRFBoard]->RFgateTrig[i & 1])) || RFgatingOff)
    {
      #ifndef TestMode
      // TestMode replaces Pv and Nv with the simulated level below, so the conversion is skipped there: the
      // Rev 3 one costs about 3 mS (pow() in double precision), which held up the main loop.
      if(RFDD->Rev == 3)
      {
         // Convert to engineering units for the Linear tech level sensors, 5th order correction.
         // y = -62.27195 + 2.06452*x - 0.025363*x^2 + 0.000161919*x^3 - 3.873611e-7*x^4 + 3.255975e-10*x^5
         Pv = Counts2Value(ADCvals[RFDD->RFCD[i & 1].RFpADCchan.Chan], &RFDD->RFCD[i & 1].RFpADCchan);
         Pv = 3.255975e-10 * pow(Pv,5) - 3.873611e-7 * pow(Pv,4) + 0.000161919 * pow(Pv,3) - 0.025363 * pow(Pv,2) + 2.06452 * Pv - 62.27195;
         Nv = Counts2Value(ADCvals[RFDD->RFCD[i & 1].RFnADCchan.Chan], &RFDD->RFCD[i & 1].RFnADCchan);
         Nv = 3.255975e-10 * pow(Nv,5) - 3.873611e-7 * pow(Nv,4) + 0.000161919 * pow(Nv,3) - 0.025363 * pow(Nv,2) + 2.06452 * Nv - 62.27195;
      }
      else if((RFDD->Rev == 2) || (RFDD->Rev == 4) || (RFDD->Rev == 6))
      {
        // This rev supports linear operation for high voltage, up to 4000Vp-p, this equation is for the RF level detector circuit.
        // Rev 2 also displays only the RF+ output. Used on the Eiceman project
        Pv = (float)Counts2Value(ADCvals[RFDD->RFCD[i & 1].RFpADCchan.Chan], &RFDD->RFCD[i & 1].RFpADCchan);
        Nv = (float)Counts2Value(ADCvals[RFDD->RFCD[i & 1].RFnADCchan.Chan], &RFDD->RFCD[i & 1].RFnADCchan);
        // This code attempts to correct for nonlinear performance near 0
        float Zc = (float)Counts2Value(0, &RFDD->RFCD[i & 1].RFpADCchan) / 0.8;
        if(Pv <= Zc) Pv = Pv - (Zc - Pv) * 4.0;   
        Zc = (float)Counts2Value(0, &RFDD->RFCD[i & 1].RFnADCchan) / 0.8;
        if(Nv <= Zc) Nv = Nv - (Zc - Nv) * 4.0;   
        if(RFDD->Rev != 6) Nv = Pv;  // Make them match for the control loop
      }
      else if(RFDD->Rev <= 1)
      {
        // This is a linear calibration using the data structure parameters
        Pv = Counts2Value(ADCvals[RFDD->RFCD[i & 1].RFpADCchan.Chan], &RFDD->RFCD[i & 1].RFpADCchan);
        Nv = Counts2Value(ADCvals[RFDD->RFCD[i & 1].RFnADCchan.Chan], &RFDD->RFCD[i & 1].RFnADCchan);
      }
      else if(RFDD->Rev == 5)
      {
        Pv = PWLlookup(i+1,0,ADCvals[RFDD->RFCD[i & 1].RFpADCchan.Chan]);
        Nv = PWLlookup(i+1,1,ADCvals[RFDD->RFCD[i & 1].RFnADCchan.Chan]);
      }
      #endif
      #ifdef TestMode
      // Simulated module, see TestSim.cpp: RF level from the drive level and frequency
      Pv = SimRFlevel(RFDD->RFCD[i & 1].DriveLevel, RFDD->RFCD[i & 1].Freq);
      Nv = Pv * (1.0 + SimNoise(0.005)) + fabs(SimNoise(0.5));   // 0.5% noise, small zero offset
      Pv = Pv * (1.0 + SimNoise(0.005)) + fabs(SimNoise(0.5));
      #endif
      // Filter with 1st order difference equation
      RFpVpps[SelectedRFBoard][i & 1] = Filter * Pv + (1 - Filter) * RFpVpps[SelectedRFBoard][i & 1];
      RFnVpps[SelectedRFBoard][i & 1] = Filter * Nv + (1 - Filter) * RFnVpps[SelectedRFBoard][i & 1];
      // Arc detection logic. If enabled the average filtered voltage is compared to the unfiltered
      // value. If a sudden change is detected then an error is flagged and the drive reduced to zero.
      // This only applies to the selected RF channel. 
      if(RFarcCH == i+1)
      {
         Pv = (Pv + Nv) / 2.0;   // Average unfiltered
         Nv = (RFpVpps[SelectedRFBoard][i & 1] + RFnVpps[SelectedRFBoard][i & 1]) / 2.0;  // Average filtered
         if((Nv > 500) && (Pv < 0.75*Nv) && (RFDDarray[SelectedRFBoard]->RFCD[i & 1].DriveLevel > 0))
         {
           DisplayMessageButtonDismiss(" Arc detected! ");
           LogMessage("RF arc detected.");
           RFarcDrv = RFDDarray[SelectedRFBoard]->RFCD[i & 1].DriveLevel;
           RFarcV   = Nv;
           RFDDarray[SelectedRFBoard]->RFCD[i & 1].DriveLevel = 0;
         }
      }
      // Limit test
      if (RFpVpps[SelectedRFBoard][i & 1] < 0) RFpVpps[SelectedRFBoard][i & 1] = 0;
      if (RFnVpps[SelectedRFBoard][i & 1] < 0) RFnVpps[SelectedRFBoard][i & 1] = 0;
      //if (abs(RFpVpps[SelectedRFBoard][i & 1]) > MaxRFVoltage) MaxRFVoltage = abs(RFpVpps[SelectedRFBoard][i & 1]);
      //if (abs(RFnVpps[SelectedRFBoard][i & 1]) > MaxRFVoltage) MaxRFVoltage = abs(RFnVpps[SelectedRFBoard][i & 1]);
      // Calculate RF head power
      V = Counts2Value(ADCvals[RFDD->RFCD[i & 1].DriveVADCchan.Chan], &RFDD->RFCD[i & 1].DriveVADCchan);
      I = Counts2Value(ADCvals[RFDD->RFCD[i & 1].DriveIADCchan.Chan], &RFDD->RFCD[i & 1].DriveIADCchan);
      #ifdef TestMode
      V = 24.0;                                             // Simulated 24 V supply
      I = SimRFpower(RFDD->RFCD[i & 1].DriveLevel) * (1.0 + SimNoise(0.005)) / V;
      #endif
      // Filter with 1st order difference equation
      Powers[SelectedRFBoard][i & 1] = Filter * (V * I) + (1 - Filter) * Powers[SelectedRFBoard][i & 1];
      if (Powers[SelectedRFBoard][i & 1] < 0) Powers[SelectedRFBoard][i & 1] = 0;
    }
    if (abs(RFpVpps[SelectedRFBoard][i & 1]) > MaxRFVoltage) MaxRFVoltage = abs(RFpVpps[SelectedRFBoard][i & 1]);
    if (abs(RFnVpps[SelectedRFBoard][i & 1]) > MaxRFVoltage) MaxRFVoltage = abs(RFnVpps[SelectedRFBoard][i & 1]);
  }
  RFcontrol();
}

void RFdriver_loop_model2(void)
{
  float fval;
  int   ival;
  
  // Process each RF driver channel. Look for changes in parameters and update as needed
  for(int c = 0; c < NumberOfRFChannels; c++)
  { 
    int b = BoardFromSelectedChannel(c);
    if(RFdriverModel2[b] == false) continue;
    int C = (c & 1);  // Driver channel number
    if(rfddarray[b] != NULL)
    {
      SelectBoard(b);

      TWIsetByte(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_CHAN, C+1);  // Select this channel on the selected board
      // Update the readback structure
      if(RFrb[b] != NULL)
      {
        TWIreadBlock(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b,TWI_RF_READ_READBACKS, (void *)RFrb[b][C], sizeof(RFreadBacks));
        if(RFrb[b][C]->RFP > MaxRFVoltage) MaxRFVoltage = RFrb[b][C]->RFP;
        if(RFrb[b][C]->RFN > MaxRFVoltage) MaxRFVoltage = RFrb[b][C]->RFN;
        if(c == SelectedRFChan)
        {
          // Update the display values
          RFpVpp = RFrb[b][C]->RFP;
          RFnVpp = RFrb[b][C]->RFN;
          Power  = RFrb[b][C]->PWR;
        }
      }
      if(Tuning2 & (TuningChannel == c))
      {
        // Get tuning status and if finished then clear flag and dismiss message
        if(TWIread8bitUnsigned(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b,TWI_RF_READ_TUNE, &ival))
        {
          if(!ival)
          {
            Tuning2 = false;
            DismissMessage();
          }
        }
      }
      if(RFstate[b][C]->update || (RFstate[b][C]->DriveLevel != RFDDarray[b]->RFCD[C].DriveLevel)) TWIsetFloat(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_DRIVE,  RFstate[b][C]->DriveLevel = RFDDarray[b]->RFCD[C].DriveLevel);
      if(RFstate[b][C]->update || (RFstate[b][C]->Freq       != RFDDarray[b]->RFCD[C].Freq))       TWIsetInt  (RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_FREQ,   RFstate[b][C]->Freq =       RFDDarray[b]->RFCD[C].Freq);
      if(RFstate[b][C]->update || (RFstate[b][C]->Setpoint   != RFDDarray[b]->RFCD[C].Setpoint))   TWIsetFloat(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_VRF,    RFstate[b][C]->Setpoint =   RFDDarray[b]->RFCD[C].Setpoint);
      if(RFstate[b][C]->update || (RFstate[b][C]->MaxDrive   != RFDDarray[b]->RFCD[C].MaxDrive))   TWIsetFloat(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_MAXDRV, RFstate[b][C]->MaxDrive =   RFDDarray[b]->RFCD[C].MaxDrive);
      if(RFstate[b][C]->update || (RFstate[b][C]->MaxPower   != RFDDarray[b]->RFCD[C].MaxPower))   TWIsetFloat(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_MAXPWR, RFstate[b][C]->MaxPower =   RFDDarray[b]->RFCD[C].MaxPower);
      if(RFstate[b][C]->update || (RFstate[b][C]->RFmode     != RFDDarray[b]->RFCD[C].RFmode))
      {
        if(RFDDarray[b]->RFCD[C].RFmode == RF_AUTO) TWIsetBool(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_MODE, true);
        else TWIsetBool(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b, TWI_RF_SET_MODE, false);
        RFstate[b][C]->RFmode = RFDDarray[b]->RFCD[C].RFmode;
      }
      // Readback Drive and Frequency in case the module changed the values
      if(TWIreadFloat(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b,TWI_RF_READ_DRIVE, &fval)) RFstate[b][C]->DriveLevel = RFDDarray[b]->RFCD[C].DriveLevel = fval;
      if(TWIread32bitInt(RFdrvCMDadd(RFDDarray[b]->EEPROMadr), b,TWI_RF_READ_FREQ, &ival)) RFstate[b][C]->Freq = RFDDarray[b]->RFCD[C].Freq = ival;
      RFstate[b][C]->update = false;      
    }
  }
}

void RFdriver_loop(void)
{
  MaxRFVoltage = 0;
  SelectedRFBoard = BoardFromSelectedChannel(SelectedRFChan);
  SelectBoard(SelectedRFBoard);
  if(ActiveDialog == &RFdriverDialog)
  {
    if(ActiveDialog->Changed) 
    {
      // This stores any changes back to the selected channels data structure
      RFDD->RFCD[SelectedRFChan & 1] = RFCD;    
      // Set the Drive level limit in the UI menu
      RFdriverDialogEntriesPage1[2].Max = RFCD.MaxDrive;
      ActiveDialog->Changed = false;
    }
    #ifdef RFdrvLowFreq
    // Model 2 RF drivers set their own clock and keep the normal range
    RFdriverDialogEntriesPage1[1].Min = RFdriverModel2[SelectedRFBoard] ? MinFreq : RFlowMinFreq;
    #endif
  }
  // Call the processing loop based on models in system
  for(int brd=0;brd<MAXRF;brd++)
  {
    if((rfddarray[brd] != NULL) && (RFdriverModel2[brd] == false))
    {
      RFdriver_loop_model1();
      break;
    }
  }
  for(int brd=0;brd<MAXRF;brd++)
  {
    if((rfddarray[brd] != NULL) && (RFdriverModel2[brd]))
    {
      RFdriver_loop_model2();
      break;
    }
  }
  // Reselect the active channel's board
  SelectedRFBoard = BoardFromSelectedChannel(SelectedRFChan);
  SelectBoard(SelectedRFBoard);
  if(RFdriverModel2[SelectedRFBoard])
  {
    // Read the ADC monitor values for the selected channel.
    RFpVpp = RFrb[SelectedRFBoard][SelectedRFChan & 1]->RFP;
    RFnVpp = RFrb[SelectedRFBoard][SelectedRFChan & 1]->RFN;
    Power = RFrb[SelectedRFBoard][SelectedRFChan & 1]->PWR;
  }
  else
  {
    // Read the ADC monitor values for the selected channel.
    RFpVpp = RFpVpps[SelectedRFBoard][SelectedRFChan & 1];
    RFnVpp = RFnVpps[SelectedRFBoard][SelectedRFChan & 1];
    Power = Powers[SelectedRFBoard][SelectedRFChan & 1];    
  }
  RFCD = RFDD->RFCD[SelectedRFChan & 1]; 
  if (ActiveDialog == &RFdriverDialog) RefreshAllDialogEntries(&RFdriverDialog);
}

// The following functions support gating.

void EnablePLL2(int add, int brd, bool state)
{
  AcquireTWI();
  int cb=SelectedBoard();
  SelectBoard(brd);
  SetPLL2enable(add,state,brd);
  if(cb != brd) SelectBoard(cb);
  ReleaseTWI();  
}

void EnablePLL3(int add, int brd, bool state)
{
  AcquireTWI();
  int cb=SelectedBoard();
  SelectBoard(brd);
  SetPLL3enable(add,state,brd);
  if(cb != brd) SelectBoard(cb);
  ReleaseTWI();    
}

// Gate ISR functions
void RF_A1_ISR(void)
{
  if(RFgatingOff) return;
  if(DIh[0][0]->test(RFDDarray[0]->RFgateTrig[0])) 
  {
    analogWrite(RFDDarray[0]->RFCD[0].PWMchan, (RFDDarray[0]->RFCD[0].DriveLevel * PWMFS) / 100);
//    if(gatedDrive[0] == 0)
    {
      if(AcquireTWI()) EnablePLL2(RFDDarray[0]->CLOCKadr,0,true);
      else TWIqueue(EnablePLL2,RFDDarray[0]->CLOCKadr,0,true);
    }
  }
  else 
  {
    analogWrite(RFDDarray[0]->RFCD[0].PWMchan, (gatedDrive[0] * PWMFS) / 100);
    if(gatedDrive[0] == 0)
    {
      if(AcquireTWI()) EnablePLL2(RFDDarray[0]->CLOCKadr,0,false);
      else TWIqueue(EnablePLL2,RFDDarray[0]->CLOCKadr,0,false);
    }
  }
}
void RF_A2_ISR(void)
{
  if(RFgatingOff) return;
  if(DIh[0][1]->test(RFDDarray[0]->RFgateTrig[1])) 
  {
    analogWrite(RFDDarray[0]->RFCD[1].PWMchan, (RFDDarray[0]->RFCD[1].DriveLevel * PWMFS) / 100);
//    if(gatedDrive[1] == 0)
    {
      if(AcquireTWI()) EnablePLL3(RFDDarray[0]->CLOCKadr,0,true);
      else TWIqueue(EnablePLL3,RFDDarray[0]->CLOCKadr,0,true);
    }
  }
  else 
  {
    analogWrite(RFDDarray[0]->RFCD[1].PWMchan, (gatedDrive[1] * PWMFS) / 100);
    if(gatedDrive[1] == 0)
    {
      if(AcquireTWI()) EnablePLL3(RFDDarray[0]->CLOCKadr,0,false);
      else TWIqueue(EnablePLL3,RFDDarray[0]->CLOCKadr,0,false);
    }
  }
}
void RF_B1_ISR(void)
{
  if(RFgatingOff) return;
  if(DIh[1][0]->test(RFDDarray[1]->RFgateTrig[0])) 
  {
    analogWrite(RFDDarray[1]->RFCD[0].PWMchan, (RFDDarray[1]->RFCD[0].DriveLevel * PWMFS) / 100);
//    if(gatedDrive[2] == 0)
    {
      if(AcquireTWI()) EnablePLL2(RFDDarray[1]->CLOCKadr,1,true);
      else TWIqueue(EnablePLL2,RFDDarray[1]->CLOCKadr,1,true);
    }
  }
  else 
  {
    analogWrite(RFDDarray[1]->RFCD[0].PWMchan, (gatedDrive[2] * PWMFS) / 100);
    if(gatedDrive[2] == 0)
    {
      if(AcquireTWI()) EnablePLL2(RFDDarray[1]->CLOCKadr,1,false);
      else TWIqueue(EnablePLL2,RFDDarray[1]->CLOCKadr,1,false);
    }
  }
}
void RF_B2_ISR(void)
{
  if(RFgatingOff) return;
  if(DIh[1][1]->test(RFDDarray[1]->RFgateTrig[1])) 
  {
    analogWrite(RFDDarray[1]->RFCD[1].PWMchan, (RFDDarray[1]->RFCD[1].DriveLevel * PWMFS) / 100);
//    if(gatedDrive[3] == 0)
    {
      if(AcquireTWI()) EnablePLL3(RFDDarray[1]->CLOCKadr,1,true);
      else TWIqueue(EnablePLL3,RFDDarray[1]->CLOCKadr,1,true);
    }
  }
  else 
  {
    analogWrite(RFDDarray[1]->RFCD[1].PWMchan, (gatedDrive[3] * PWMFS) / 100);
    if(gatedDrive[3] == 0)
    {
      if(AcquireTWI()) EnablePLL3(RFDDarray[1]->CLOCKadr,1,false);
      else TWIqueue(EnablePLL3,RFDDarray[1]->CLOCKadr,1,false);
    }
  }
}

//
// This section contains all the serial command processing routines.
//

// Reports the number of RF output channels available.
void RFnumber(void)
{
  SendACKonly;
  if (!SerialMute) serial->println(NumberOfRFChannels);
}

// Tests the channel number if invalid its NAKed and false is returned.
bool IsChannelValid(int channel, bool Response = true)
{
  if ((channel >= 1) && (channel <= NumberOfRFChannels)) return true;
  if(!Response) return false;
  SetErrorCode(ERR_BADARG);
  SendNAK;
  return false;
}

// Set a channels frequency
void RFfreq(int channel, int freq)
{
  if (!IsChannelValid(channel)) return;
  // If freq value is invalid send NAK and exit
  #ifdef RFdrvLowFreq
  // Model 2 RF drivers set their own clock and keep the normal range
  if ((freq < (RFdriverModel2[BoardFromSelectedChannel(channel - 1)] ? MinFreq : RFlowMinFreq)) || (freq > MaxFreq)) BADARG;
  #else
  if ((freq < MinFreq) || (freq > MaxFreq)) BADARG;
  #endif
  // If here ACK the command and set the frequency
  SendACK;
  RFDDarray[BoardFromSelectedChannel(channel - 1)]->RFCD[(channel - 1) & 1].Freq = freq;
}

void RFdrive(int channel, float Drive)
{
  int   i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel,false)) return;
  i = BoardFromSelectedChannel(channel - 1);
  // If Drive value is invalid exit
  if ((Drive < 0) || (Drive > RFDDarray[i]->RFCD[(channel - 1) & 1].MaxDrive)) return;
  RFDDarray[i]->RFCD[(channel - 1) & 1].DriveLevel = Drive;
}

void RFdrive(char *Chan, char *Val)
{
  int   channel, i;
  float Drive;

  sscanf(Chan, "%d", &channel);
  sscanf(Val, "%f", &Drive);
  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  i = BoardFromSelectedChannel(channel - 1);
  // If Drive value is invalid send NAK and exit
  if ((Drive < 0) || (Drive > RFDDarray[i]->RFCD[(channel - 1) & 1].MaxDrive)) BADARG;
  // If here ACK the command and set the drive level
  SendACK;
  RFDDarray[i]->RFCD[(channel - 1) & 1].DriveLevel = Drive;
  if (channel - 1 == SelectedRFChan) RFCD.DriveLevel = Drive;
}

void RFvoltage(int channel, float Voltage)
{
  int   i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel,false)) return;
  // If Drive value is invalid exit
  if ((Voltage < 0) || (Voltage > 5000.0)) return;
  i = BoardFromSelectedChannel(channel - 1);
  RFDDarray[i]->RFCD[(channel - 1) & 1].Setpoint = Voltage;
  if (channel - 1 == SelectedRFChan) RFCD.Setpoint = Voltage;
}

void RFvoltage(char *Chan, char *Val)
{
  int   channel, i;
  float Voltage;

  sscanf(Chan, "%d", &channel);
  sscanf(Val, "%f", &Voltage);
  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  // If Drive value is invalid send NAK and exit
  if ((Voltage < 0) || (Voltage > 4000.0)) BADARG;
  // If here ACK the command and set the drive level
  SendACK;
  i = BoardFromSelectedChannel(channel - 1);
  RFDDarray[i]->RFCD[(channel - 1) & 1].Setpoint = Voltage;
  if (channel - 1 == SelectedRFChan) RFCD.Setpoint = Voltage;
}

// Reports the selected channels mode, MANUAL or AUTO
void RFmodeReport(int channel)
{
  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  // report the mode
  SendACKonly;
  if(SerialMute) return;
  int i = BoardFromSelectedChannel(channel - 1);
  if(RFDDarray[i]->RFCD[(channel - 1) & 1].RFmode == RF_MANUAL) serial->println("MANUAL");
  else serial->println("AUTO");
}

// Sets the selected channels mode, MANUAL or AUTO
void RFmodeSet(char *chan, char *mode)
{
  int    channel;
  String sToken;

  sToken = chan;
  channel = sToken.toInt();
  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  sToken = mode;
  if((sToken != "AUTO") && (sToken != "MANUAL"))
  {
    SetErrorCode(ERR_BADARG);
    SendNAK;
    return;    
  }
  SendACK;
  int i = BoardFromSelectedChannel(channel - 1);
  if(sToken == "MANUAL") RFDDarray[i]->RFCD[(channel - 1) & 1].RFmode = RF_MANUAL;
  else 
  {
    if(RFdriverModel2[i])
      RFDDarray[i]->RFCD[(channel - 1) & 1].Setpoint = (RFrb[i][(channel - 1) & 1]->RFP + RFrb[i][(channel - 1) & 1]->RFN) / 2;
    else
      RFDDarray[i]->RFCD[(channel - 1) & 1].Setpoint = (RFpVpps[i][(channel - 1) & 1] + RFnVpps[i][(channel - 1) & 1]) / 2;
    RFDDarray[i]->RFCD[(channel - 1) & 1].RFmode = RF_AUTO;
  }
  // If this channel is displayed on the MIPS UI then update
  if((channel-1) == SelectedRFChan)
  {
    RFCD.Setpoint = RFDDarray[i]->RFCD[(channel - 1) & 1].Setpoint;
    RFCD.RFmode = RFDDarray[i]->RFCD[(channel - 1) & 1].RFmode;
    if(RFDDarray[i]->RFCD[(channel - 1) & 1].RFmode == RF_MANUAL) strcpy(RFmode, "MANUAL");
    else strcpy(RFmode, "AUTO");
    RFmodeChange();
    // If this page is being dispayed then refresh
    if(ActiveDialog == &RFdriverDialog) DialogBoxDisplay(&RFdriverDialog);
  }
}

// Report a channels frequency
void RFfreqReport(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  // Report the channels frequency
  SendACKonly;
  i = BoardFromSelectedChannel(channel - 1);
  if (!SerialMute) serial->println(RFDDarray[i]->RFCD[(channel - 1) & 1].Freq);
}

// Auto tune a selected channel
void RFautoTune(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  // Exit if we are already tuning
  if((Tuning) || (Tuning2))
  {
    SetErrorCode(ERR_TUNEINPROCESS);
    SendNAK;
    return;
  }
  // Exit if not in manual mode for this channel
  i = BoardFromSelectedChannel(channel - 1);
  if(RFDDarray[i]->RFCD[(channel - 1) & 1].RFmode != RF_MANUAL)
  {
    SetErrorCode(ERR_NOTINMANMODE);
    SendNAK;
    return;    
  }
  // Set the tune flag and exit
  SendACK;
  if(RFdriverModel2[i])
  {
    Tuning2 = true;
    TuningChannel = channel-1;
    TWIsetByte(RFdrvCMDadd(RFDDarray[i]->EEPROMadr), i, TWI_RF_SET_CHAN, (TuningChannel & 1) +1);
    TWIcmd(RFdrvCMDadd(RFDDarray[i]->EEPROMadr), i, TWI_RF_SET_ATUNE);
    DisplayMessage("Tune in process");
  }
  else
  {
    TuneRFChan = channel - 1;
    TuneRequest = true;
    TuneReport = true;   // Causes the auto tune algorithm to send report
  }
}

// Auto retune a selected channel, this function starts and the current freq and power settings and
// peaks the output by making small adjustments
void RFautoRetune(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  // Exit if we are already tuning
  if((Tuning) || (Tuning2))
  {
    SetErrorCode(ERR_TUNEINPROCESS);
    SendNAK;
    return;
  }
  // Exit if not in manual mode for this channel
  i = BoardFromSelectedChannel(channel - 1);
  if(RFDDarray[i]->RFCD[(channel - 1) & 1].RFmode != RF_MANUAL)
  {
    SetErrorCode(ERR_NOTINMANMODE);
    SendNAK;
    return;    
  }
  #ifdef RFdrvLowFreq
  // Retune steps 1 kHz at a time and ends clamped to TuneMinFreq, it cannot work below it
  if(RFDDarray[i]->RFCD[(channel - 1) & 1].Freq < TuneMinFreq) BADARG;
  #endif
  // Set the tune flag and exit
  SendACK;
  if(RFdriverModel2[i])
  {
    Tuning2 = true;
    TuningChannel = channel-1;
    TWIsetByte(RFdrvCMDadd(RFDDarray[i]->EEPROMadr), i, TWI_RF_SET_CHAN, (TuningChannel & 1) +1);
    TWIcmd(RFdrvCMDadd(RFDDarray[i]->EEPROMadr), i, TWI_RF_SET_RTUNE);
    DisplayMessage("Retune in process");
  }
  else
  {
    TuneRFChan = channel - 1;
    RetuneRequest = true;
    TuneReport = true;   // Causes the auto tune algorithm to send report
  }
}

void RFvoltageReportP(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  SendACKonly;
  i = BoardFromSelectedChannel(channel - 1);
  if(SerialMute) return;
  if(RFdriverModel2[i]) serial->println(RFrb[i][(channel - 1) & 1]->RFP);
  else serial->println(RFpVpps[i][(channel - 1) & 1]);
}

void RFvoltageReportN(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  SendACKonly;
  i = BoardFromSelectedChannel(channel - 1);
  if(SerialMute) return;
  if(RFdriverModel2[i]) serial->println(RFrb[i][(channel - 1) & 1]->RFN);
  else serial->println(RFnVpps[i][(channel - 1) & 1]);
}

void RFdriveReport(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  SendACKonly;
  i = BoardFromSelectedChannel(channel - 1);
  if (!SerialMute) serial->println(RFDDarray[i]->RFCD[(channel - 1) & 1].DriveLevel);
}

// Reports the voltage setpoint
void RFvoltageReport(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  SendACKonly;
  i = BoardFromSelectedChannel(channel - 1);
  if (!SerialMute) serial->println(RFDDarray[i]->RFCD[(channel - 1) & 1].Setpoint);
}

void RFheadPower(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  SendACKonly;
  i = BoardFromSelectedChannel(channel - 1);
  if(SerialMute) return;
  if(RFdriverModel2[i]) serial->println(RFrb[i][(channel - 1) & 1]->PWR);
  else serial->println(Powers[i][(channel - 1) & 1]);
}

void GetRFpwrLimit(int channel)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  SendACKonly;
  i = BoardFromSelectedChannel(channel - 1);
  if(SerialMute) return;
  if(RFdriverModel2[i])
  {
    RFdriverData2 *rfd = (RFdriverData2 *)RFDDarray[i];
    serial->println(rfd->PowerLimit);
  }
  else serial->println(RFDDarray[i]->PowerLimit);
}

void SetRFpwrLimit(int channel, int Power)
{
  int i;

  // If channel is invalid send NAK and exit
  if (!IsChannelValid(channel)) return;
  if((Power < 1) || (Power > 100)) BADARG;
  SendACK;
  i = BoardFromSelectedChannel(channel - 1);
  if(RFdriverModel2[i])
  {
    RFdriverData2 *rfd = (RFdriverData2 *)RFDDarray[i];
    rfd->PowerLimit = Power;
    if(i == SelectedRFBoard)
    {
      RFdriverData2 *rfd = (RFdriverData2 *)RFDD;
      rfd->PowerLimit = Power;
    }
  }
  else 
  {
    RFDDarray[i]->PowerLimit = Power;
    if(i == SelectedRFBoard) RFDD->PowerLimit = Power;
  }
}

// Reports the frequency and Vpp for + and - channels for each RF channel in system.
void RFreportAll(void)
{
  int  i,brd;

  if (SerialMute) return;
  SendACKonly;
  // Walk every possible channel, MAXRF boards x 2 channels. IsChannelValid stops
  // us at NumberOfRFChannels so systems with fewer boards report fewer channels.
  for(i=1;i<=MAXRF*2;i++)
  {
    if (!IsChannelValid(i,false)) break;
    brd = BoardFromSelectedChannel(i - 1);
    if(i > 1) serial->print(",");
    serial->print(RFDDarray[brd]->RFCD[(i - 1) & 1].Freq);
    serial->print(",");
    serial->print(RFDDarray[brd]->RFCD[(i - 1) & 1].DriveLevel);
    serial->print(",");
    if(RFdriverModel2[brd])
    {
      serial->print(RFrb[brd][(i - 1) & 1]->RFP);
      serial->print(",");
      serial->print(RFrb[brd][(i - 1) & 1]->RFN);
    }
    else
    {
      serial->print(RFpVpps[brd][(i - 1) & 1]);
      serial->print(",");
      serial->print(RFnVpps[brd][(i - 1) & 1]);
    }
  }
  serial->println("");
}

// Sets the defined channels calibration parameters to the values passed. The 
// parameters are in the ring buffer when this function is called.
// channel,slope, intercept
// This function sets the pos and neg monitor calibration to the same values.
void RFcalParms(void)
{
   char   *Token;
   String sToken;
   int    ch,brd;
   float  m,b;

   while(1)
   {
     // Read all the arguments
     GetToken(true);
     if((Token = GetToken(true)) == NULL) break;
     sToken = Token;
     ch = sToken.toInt();
     GetToken(true);
     if((Token = GetToken(true)) == NULL) break;
     sToken = Token;
     m = sToken.toFloat();
     GetToken(true);
     if((Token = GetToken(true)) == NULL) break;
     sToken = Token;
     b = sToken.toFloat();
     if((Token = GetToken(true)) == NULL) break;
     if(Token[0] != '\n') break;
     // Test the channel and exit if error
     if (!IsChannelValid(ch,false)) break;
     brd = BoardFromSelectedChannel(ch - 1);
     RFDDarray[brd]->RFCD[(ch-1) & 1].RFpADCchan.m = m;
     RFDDarray[brd]->RFCD[(ch-1) & 1].RFpADCchan.b = b;
     RFDDarray[brd]->RFCD[(ch-1) & 1].RFnADCchan.m = m;
     RFDDarray[brd]->RFCD[(ch-1) & 1].RFnADCchan.b = b;  
     SendACK;
     return;
   }
   // If here then we had bad arguments!
  SetErrorCode(ERR_BADARG);
  SendNAK;
  
}

// This function saves the RF driver module data to EEPROM. All detected RF modules are saved.
// Write the current board parameters to the EEPROM on the RFdriver board.
void SaveRF2EEPROM(void)
{
  int  brd;
  bool berr = false;
  
  brd = SelectedBoard();
  for(int b=0; b<MAXRF; b++)
  {
    if(rfddarray[b] != NULL)
    {
      SelectBoard(b);
      if (WriteEEPROM(RFDDarray[b], RFDDarray[b]->EEPROMadr, 0, sizeof(RFdriverData)) != 0) berr = true;
    }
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

// RESTOREM,RF. Restores every RF driver module from its EEPROM, as the front panel "Restore
// settings" does for the selected one. NAKs with ERR_EEPROMREAD if any module could not be restored.
void RestoreRFfromEEPROM(void)
{
  int          brd;
  bool found = false;
  bool         berr = false;
  RFdriverData rfdd;

  brd = SelectedBoard();
  for(int b=0; b<MAXRF; b++)
  {
    if(rfddarray[b] == NULL) continue;
    found = true;
    SelectBoard(b);
    if((ReadEEPROM(&rfdd, RFDDarray[b]->EEPROMadr, 0, sizeof(RFdriverData)) != 0) || (strcmp(rfdd.Name, RFDDarray[b]->Name) != 0))
    {
      berr = true;
      continue;
    }
    rfdd.EEPROMadr = RFDDarray[b]->EEPROMadr;
    // The stored size cannot be trusted, never copy more than the structure
    if((rfdd.Size <= 0) || (rfdd.Size > (int)sizeof(RFdriverData))) rfdd.Size = sizeof(RFdriverData);
    memcpy(RFDDarray[b], &rfdd, rfdd.Size);
    RFDDarray[b]->Size = sizeof(RFdriverData);
  }
  SelectBoard(brd);
  if(!found) BADARG;   // No module of this type
  // Reload the selected channel's UI copy, SelectChannel also sets the board select
  SelectChannel();
  SelectBoard(brd);
  if(berr)
  {
    SetErrorCode(ERR_EEPROMREAD);
    SendNAK;
    return;
  }
  SendACK;
}

// This routine processes the RFgateDisable command. If disabled the flag is set and all the 
// RF channels are enabled
void RFgateDisable(char *cmd)
{
  String sToken;
  int    i,brd;

  sToken = cmd;
  if(sToken == "TRUE")
  {
    RFgatingOff = true;
    // Enable all channels
    for (i = 0; i < NumberOfRFChannels; i++)
    {
      brd = BoardFromSelectedChannel(i);
      if(rfddarray[brd] == NULL) continue;
      if(RFdriverModel2[brd]) continue;
      SelectBoard(brd);
      if((i & 1) == 0) EnablePLL2(RFDDarray[brd]->CLOCKadr,brd,true);
      else EnablePLL3(RFDDarray[brd]->CLOCKadr,brd,true);
    }
  }
  else if(sToken == "FALSE") RFgatingOff = false;
  else BADARG;
  SendACK;
}

// This routine will set the Auto Tune abort flag
void SetRFautoTuneAbort(void)
{
  TuneAbort = true;
  SendACK;
}

// Software calibration functions to make minor adjustment to the RF level readback detectors. 
// These routines interate to converge on the desired output. To use this feature you need
// to set the RF level and read its level then calibrate the channel by defining the desired
// readback level.
void RFcalP(char *channel, char *Vpp)
{
  String sToken;
  int ch,brd,ADCraw;
  float vpp,MVpp;

  sToken = channel;
  ch = sToken.toInt();
  sToken = Vpp;
  vpp = sToken.toFloat();
  if (!IsChannelValid(ch,false)) return;
  brd = BoardFromSelectedChannel(ch - 1);
  if(vpp < 0.0)
  {
    RFDDarray[brd]->RFCD[(ch-1) & 1].RFpADCchan.m = 32;
    SendACK;
    return;
  }
  if(RFdriverModel2[brd])
  {
    SendACK;
    TWIsetByte(RFdrvCMDadd(RFDDarray[brd]->EEPROMadr), brd, TWI_RF_SET_CHAN, ((ch-1) & 1) +1);
    TWIsetFloat(RFdrvCMDadd(RFDDarray[brd]->EEPROMadr), brd, TWI_RF_CALP, vpp);
    return;
  }
  // Read the ADC value for the current settings.
  ADCraw = AD7998(RFDDarray[brd]->ADCadr, RFDDarray[brd]->RFCD[(ch-1) & 1].RFpADCchan.Chan, 100);
  // Adj m to find calibration match
  for(int i=0;i<100000;i++)
  {
    MVpp = RFdriverCounts2Volts(RFDDarray[brd]->Rev, ADCraw, &RFDDarray[brd]->RFCD[(ch-1) & 1].RFpADCchan);
    RFDDarray[brd]->RFCD[(ch-1) & 1].RFpADCchan.m -= 10*(vpp - MVpp)/vpp;
    if((vpp - MVpp) < 1) break;
    WDT_Restart(WDT);
  }
  SendACK;
}

void RFcalN(char *channel, char *Vpp)
{
  String sToken;
  int ch,brd,ADCraw;
  float vpp,MVpp;

  sToken = channel;
  ch = sToken.toInt();
  sToken = Vpp;
  vpp = sToken.toFloat();
  if (!IsChannelValid(ch,false)) return;
  brd = BoardFromSelectedChannel(ch - 1);
  if(vpp < 0.0)
  {
    RFDDarray[brd]->RFCD[(ch-1) & 1].RFnADCchan.m = 32;
    SendACK;
    return;
  }
  if(RFdriverModel2[brd])
  {
    SendACK;
    TWIsetByte(RFdrvCMDadd(RFDDarray[brd]->EEPROMadr), brd, TWI_RF_SET_CHAN, ((ch-1) & 1) +1);
    TWIsetFloat(RFdrvCMDadd(RFDDarray[brd]->EEPROMadr), brd, TWI_RF_CALN, vpp);
    return;
  }
  // Read the ADC value for the current settings.
  ADCraw = AD7998(RFDDarray[brd]->ADCadr, RFDDarray[brd]->RFCD[(ch-1) & 1].RFnADCchan.Chan, 100);
  // Adj m to find calibration match
  for(int i=0;i<100000;i++)
  {
    MVpp = RFdriverCounts2Volts(RFDDarray[brd]->Rev, ADCraw, &RFDDarray[brd]->RFCD[(ch-1) & 1].RFnADCchan);
    RFDDarray[brd]->RFCD[(ch-1) & 1].RFnADCchan.m -= 10*(vpp - MVpp)/vpp;
    if((vpp - MVpp) < 1) break;
    WDT_Restart(WDT);
  }
  SendACK;
}

//
// The following functions support the piece wise linear calibration model.
//

// These functions will generate the calibration table. The user will adjust the 
// drive to set a desired voltage and then enter the value. Up to ten points
// be definded. Enter an empty string to terminate data entry. It is assumed 
// that the channel has been tuned and is properly connected.
// channel is 1 through number of channels
// phase is RF+ or RF-
uint8_t PWLch;

void RFdriveAllowADJ(void)
{
  int   brd;
  float Drive;
  
  // Call the task system to allow all system processing
  control.run();
  // Process any encoder event
  if (ButtonRotated)
  {
    ButtonRotated = false;
    Drive = ((float)encValue)/10.0;
    encValue = 0;
    // Get the RFdiver structure and adjust the drive level 
    if (!IsChannelValid(PWLch,false)) return;
    brd = BoardFromSelectedChannel(PWLch - 1);
    // If Drive value is invalid exit
    Drive += RFDDarray[brd]->RFCD[(PWLch - 1) & 1].DriveLevel;
    if ((Drive < 0) || (Drive > RFDDarray[brd]->RFCD[(PWLch - 1) & 1].MaxDrive)) return;
    RFDDarray[brd]->RFCD[(PWLch - 1) & 1].DriveLevel = Drive;
    if (PWLch - 1 == SelectedRFChan) RFCD.DriveLevel = Drive;
  }
}

void genPWLcalTable(char *channel, char *phase)
{
  String sToken;
  char   *res;
  int    brd,ph,i;
  float  Drive;
  
  sToken = channel;
  PWLch = sToken.toInt();
  if (!IsChannelValid(PWLch,false)) return;
  brd = BoardFromSelectedChannel(PWLch - 1);
  if(RFdriverModel2[brd])
  {
    // Send the user instructions.
    serial->println("This version of the RF driver requires you to");
    serial->println("connect to the modules USB port or to use");
    serial->println("the TWITALK capability. This calibration is");
    serial->println("Performed using the modules CPU and host");
    serial->println("interface.");
    return;
  }
  sToken = phase;
  if((sToken != "RF+") && (sToken != "RF-")) BADARG;
  if(sToken == "RF+") ph = 0;
  else ph = 1;
  // Send the user instructions.
  serial->println("This function will generate a piecewise linear");
  serial->println("calibration table. Set the drive level to reach");
  serial->println("desired calibration points and then enter the");
  serial->println("measured value to the nearest volt. Press enter");
  serial->println("When finished. Voltage must be increasing!");
  // Loop to allow user to adjust drive and enter measured voltage
  RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].num = 0;
  i=0;
  Drive = RFDDarray[brd]->RFCD[(PWLch - 1) & 1].DriveLevel;
  while(true)
  {
     serial->print("\nPoint ");
     serial->println(i+1);
     res = UserInput("Enter measured voltage: ", RFdriveAllowADJ);
     if( res == NULL) break;
     sToken = res;
     RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].Value[i] = sToken.toInt();
     // Read the ADC raw counts
     SelectBoard(BoardFromSelectedChannel(PWLch - 1));
     if(ph == 0) RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].ADCvalue[i] = AD7998(RFDDarray[brd]->ADCadr, RFDDarray[brd]->RFCD[(PWLch - 1) & 1].RFpADCchan.Chan, 100);
     else RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].ADCvalue[i] = AD7998(RFDDarray[brd]->ADCadr, RFDDarray[brd]->RFCD[(PWLch - 1) & 1].RFpADCchan.Chan, 100);
     i++;
     RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].num = i;
     if(i>=MAXPWL) break;
  }
  serial->println("");
  // Report the table
  serial->print("Number of table entries: ");
  serial->println(RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].num);
  for(i=0;i<RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].num;i++)
  {
    serial->print(RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].Value[i]);
    serial->print(",");
    serial->println(RFDDarray[brd]->PWLcal[(PWLch - 1) & 1][ph].ADCvalue[i]);
  }
  // Done!
  serial->println("\nData entry complete!");
  RFDDarray[brd]->RFCD[(PWLch - 1) & 1].DriveLevel = Drive;
  if (PWLch - 1 == SelectedRFChan) RFCD.DriveLevel = Drive;
}

// This function will use the selected piecewise linear table to convert the 
// adcval to output voltage.
// ch = Rf channel 1 through maximum RF channels
// ph = phase, 0 = RF+, 1 = RF-
float PWLlookup(int ch, int ph, int adcval)
{
  int            brd;
  PWLcalibration *pwl;
  
  if (!IsChannelValid(ch,false)) return 0;
  brd = BoardFromSelectedChannel(ch - 1);
  pwl = &RFDDarray[brd]->PWLcal[(ch - 1) & 1][ph];
  return PWLlookup(pwl,adcval);
}

// The following functions support analog voltage control of the RFdriver module. 
// ADC0 controls RFdriver channel 1 and ADC1 controls RFdriver channel 1. 

// This commands sets up an ADC channel and sets the ADC input gain. The gain is
// used to convert the ADC counts to a 0 to 10V range.
// chan is 1 or 2
// gain is a float that is multiplied by the ADC count
void setupADCRFcontrol(char *chan, char *gain)
{
  String token;

  token = chan;
  int adc = token.toInt() - 1;
  token = gain;
  float adcgain = token.toFloat();
  if((adc!=0)&&(adc!=1)) BADARG;
  if(BoardFromSelectedChannel(adc)==-1) BADARG;
  if(RFdriverModel2[BoardFromSelectedChannel(adc)]) BADARG;
  if(adcRFcontrol[adc] == NULL) adcRFcontrol[adc] = new ADCcontrolRF;
  adcRFcontrol[adc]->gain = adcgain;
  adcRFcontrol[adc]->RFchan = adc + 1;
  adcRFcontrol[adc]->enable = false;
  SendACK;
}
void setADCRFenable(char *chan, char *value)
{
  String token;

  token = chan;
  int adc = token.toInt() - 1;
  if((adc!=0)&&(adc!=1)) BADARG;
  if(BoardFromSelectedChannel(adc)==-1) BADARG;
  if(RFdriverModel2[BoardFromSelectedChannel(adc)]) BADARG;
  if(adcRFcontrol[adc] == NULL) BADARG;
  token = value;
  if(token == "TRUE") adcRFcontrol[adc]->enable = true;
  else if(token == "FALSE") adcRFcontrol[adc]->enable = false;
  else BADARG;
  SendACK;
}
void getADCRFenable(char *chan)
{
  String token;

  token = chan;
  int adc = token.toInt() - 1;
  if((adc!=0)&&(adc!=1)) BADARG;
  if(BoardFromSelectedChannel(adc)==-1) BADARG;
  if(RFdriverModel2[BoardFromSelectedChannel(adc)]) BADARG;
  if(adcRFcontrol[adc] == NULL) BADARG;
  SendACKonly;
  if(SerialMute) return;
  if(adcRFcontrol[adc]->enable) serial->println("TRUE");
  else serial->println("FALSE");
} 

void setRFgatedDrv(char *Chan, char *Val)
{
  int ch;
  String token;

  token = Chan;
  ch = token.toInt();
  if (!IsChannelValid(ch)) return;
  int brd = BoardFromSelectedChannel(ch - 1);
  if(RFdriverModel2[brd]) BADARG;
  token = Val;
  gatedDrive[ch - 1] = token.toFloat();
  if(gatedDrive[ch - 1] < 0) gatedDrive[ch - 1] = 0;
  if(gatedDrive[ch - 1] > RFDDarray[brd]->RFCD[ch & 1].MaxDrive) gatedDrive[ch - 1] = RFDDarray[brd]->RFCD[ch & 1].MaxDrive;
  SendACK;
}
void getRFgatedDrv(int Chan)
{
  if (!IsChannelValid(Chan)) return;
  if(RFdriverModel2[BoardFromSelectedChannel(Chan - 1)]) BADARG;
  SendACKonly;
  if(SerialMute) return;
  serial->println(gatedDrive[Chan - 1]);
}
