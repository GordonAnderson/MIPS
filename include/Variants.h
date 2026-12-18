//
// Hardware variants for the MIPS controller.
//
// This file contains all the possible board data structures and their default values. This allows a user
// to setup a board to initial conditions.
//
//
#ifndef Variants_h
#define Variants_h

// Set false to disable sections of code when the application is built. This was added with rev 1.154 to
// manage the memory problem. Options are provided for modules that are not very common.
// Make sure to include all the header files that depend on these flags directly after these
// definitions.
// The state is the flags will add a letter to the end of the version number to signal the version
// of the code that is being built. If no letter is added that all options are false.
#define FAIMSFBcode     false    // appends b to version
#define FAIMScode       false    // appends f to version
#define HOFAIMcode      false    // appends h to version
#define HVPScode        false    // appends v to version
#define DMSDMSMB        false    // appends d to version
#define DCBanalog       false    // appends a to version
#define DCBcurrent      false    // appends c to version
#define DCBswitchCode   false    // appends s to version
#define HVPSinterface   false    // appends i to version

#define DCBtripsESI

// Set true to blank the display on main power loss (USB powering the controller) by turning off
// its backlight only, with no SPI display writes. With main power off, unpowered modules can load
// the shared SPI clock line so display writes fail and the screen goes blank or garbled. When false
// the "MIPS power is off" message is drawn as before. Does not add a letter to the version.
#define PowerOffBlankDisplay  false

// Set true for TWI1SCAN to probe only the normal I2C addresses, 0x08 to 0x77, and skip the reserved
// ones (shown blank in the map). 0x00 is the general call: an MCP4725 DAC (QUADcount threshold DAC)
// and other devices answer it, and the Due Wire library sends a data byte with every probe, so a
// full scan sends a general call command to every such device. False scans 0x00 to 0x7F as before.
// Does not add a letter to the version.
#define TWI1scanSkipReserved  true

#include "Errors.h"
#include "DIO.h"
#include "Hardware.h"
#include "TWIext.h"
#include "Menu.h"
#include "Dialog.h"
#include "DCbias.h"
#include "DCbiasCtrl.h"
#include "RFdriver.h"
#include "Twave.h"
#include "FAIMS.h"
#include "ESI.h"
#include "Filament.h"
#include "ARB.h"
#include "WiFi.h"
#include "HOFAIMS.h"
#include "DAC.h"
#include "RFamp.h"
#include "Serial.h"
#include "Table.h"
#include "DCbiasList.h"
#include "FILEIO.h"
#include "softRTC.h"
#include "DateTime.h"
#include "Log.h"
#include "HVPS.h"

#include "DMSDMSMB.h"
#include "FPGA.h"
#include "HVPSinterface.h"
#include "FAIMSfb.h"
#include "DCBcurrent.h"
#include "DCBswitch.h"

// Test mode flags, uncomment to enable selected test mode. TestMode is for host software testing
// on a bare Arduino Due; build it with "pio run -e dueTest" instead of editing this file. Any test
// flag adds "t" to the version and firmware file name. See MIPS_TESTMODE_PLAN.md.
//#define TestMode
//#define TestFilament
//#define TestTwave

#if defined(TestMode) || defined(TestFilament) || defined(TestTwave)
#pragma message "MIPS test mode build."
#endif

#define NumModAdd  6

extern const uint8_t ModuleAddresses[];

extern bool     Suspend;
extern bool     EnableSerialNavigation;
extern uint32_t BrightTime;

extern uint32_t TWIfails;

extern bool     Serial1Echo;

extern softRTC rtc;

#define EnableSerial
#define SerialBAUD    9600

// Processor timer assignment to various MIPS modules.
// If timer 6 is used then you can not have a RF driver at
// board address of 0, or jumper position A. Timer 6 output
// is the same pin used for RF drive channel 1 power control.
// Display backlight pin uses timer 7 for the PWM signal
// generation.
#define    TMR_TrigOut        3       // Used to generate freq source on trigger output line
#define    TMR_TwaveClk       2       // Used for the Twave clock in compressor mode
#define    TMR_TwaveCmp       4       // Used for the Twave multi pass compressor table
#define    TMR_Table          8       // Used for the pulse sequence tables, must be 8 because of hardware needs
#define    TMR_Profiles       Timer5  // Used for the profile toggling function
#define    TMR_DCbiasPulse    5       // Used to generate a pulse on a DC bias channel
#define    TMR_servos         4       // Used by the HOFAIMS module to drive the servos
#define    TMR_ARBclock       6       // Used for common clock generation for ARB
#define    TMR_DelayedTrigger 0       // Used by the delayed trigger capability
#define    TMR_ADCclock       1       // Used by the ADC digitizer function
#define    FAIMSFB_ScanClock  6       // Used to generate scan clock in FAIMSFB module
#define    TMR_RampClock      2       // Used to generate voltage ramps in table mode

// Table mode software clock input pin, use S (DI2), default
#define    SoftClockDIO DI2

// MIPS system level configuration data structure
typedef struct
{
  int16_t  Size;
  char     Name[20];          // Holds the MIPS box name
  int      Rev;               // Holds the hardware rev level
  uint8_t  DOlsb;             // Digital output image registers, LSB
  uint8_t  DOmsb;             // Digital output image registers, MSB
  int      StartupDelay;      // Startup delay in seconds
  bool     StartupHold;       // If this flag is true then MIPS will hold for button press before startup
  bool     PowerEnable;       // Enables the power supply for the DCbias board if true 
  float    VerrorThreshold;   // Trip threshold for the DCbias supply output monitor
  char     StartupMacro[20];  // This macro is played when the system powers up
  bool     UseAnalog;         // If true then the analog module is tested for on power up
  bool     UseWiFi;           // If true then the WiFi module is tested for on power up
  char     BootImage[20];     // Defines a image (bmp) to load at boot up, if found and loaded then the display
                              // is disabled.
  int      BackLight;         // Backlight level in percent
  bool     Ser1ena;           // If true then serial port 1 is avalibale for general IO
  int      signature;         // This is used to validate a restore from flash function, 0xA55AE99E
  bool     DisableDisplay;    // Save the disable display state
  bool     TWIhardware;       // If true use hardware interface to read ADC else bit bang
  bool     TableRetrig;       // If true the time table is retriggerable
  bool     EnetUseTWI;        // If true the ethernet interface uses the TWI (wire1) interface
  char     InterlockIn;       // Interlock digital input
  char     InterlockOut;      // Interlock digital output
  int8_t   DisplayXoff;       // Display offset in pixels, X (right) and Y (down), 0 to DSPOFFMAX, set with
  int8_t   DisplayYoff;       // SDSPXY. These were reserved[2], always saved as 0, so older saved configs
                              // load with no offset and the struct size is unchanged.
  bool     UseBRDSEL;         // True if board select line is used, this is the default case
  int8_t   DIinvert;          // This 8 bit mask is xored with the digital inputs. This allows inverting
                              // selected bits.
} MIPSconfigStruct;

void   DisplayIntensity(void);
void   SetBackLight(void);

extern MIPSconfigStruct MIPSconfigData;
extern const TwaveData Twave_Rev1;
extern const TwaveData Twave_Rev2;
extern const TwaveData Twave_Rev3;
extern const RFdriverData  RFDD_A_Rev_1; 
extern const RFdriverData  RFDD_B_Rev_1;
extern const DCbiasData  DCbD_250_Rev_1;
extern const DCbiasData  DCbD_250_Rev_2;
extern const DCbiasData  DCbD_50_Rev_1;
extern const FAIMSdata  FAIMS_Rev_1;
extern const ESIdata  ESI_Rev_1;
extern const FilamentData FILAMENT_Rev_1;
extern const ARBdata  ARB_Rev_1;
extern const WiFiData  WiFi_Rev_1;
extern const HOFAIMSdata  HOFAIMS_Rev_1;
extern const DACdata DAC_Rev1;
extern const RFAdata RFA_Rev1;
extern const FPGAmodule FPGA_Rev1;

// List of all possible board addresses. These addresses are those of the EEPROM on the modules
extern const char *BoardAddressList;

// List of board names used to allow user to select a board by name for initial setup of re-init
extern const char *BoardVariantsNames;

// List of variant board default data structure pointers with a one to one correspondence to list of board names
extern const void * const BoardVariants[];

// Prototype for functions in MIPS
void ReadAllSerial(void);

#endif
