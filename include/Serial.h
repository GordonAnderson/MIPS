/*
 * Serial.h
 *
 * Created: 10/16/2014
 *  Author: Gordon Anderson
 */
#ifndef SERIAL_H_
#define SERIAL_H_

#include <Arduino.h>
#include "SD.h"
#include "Adafruit_ILI9340.h"

#if defined(__SAM3X8E__)
#undef F
#ifndef F
#define F(string_literal) string_literal
#endif
#endif


extern Stream *serial;

extern Stream *redirect;
extern char redirectPort;

extern bool SerialMute;

extern bool LEDoverride;
extern int  LEDstate;
extern bool DisableDisplay;

extern void About(void);
extern void SetModuleRev(void);
extern void ProcessEthernet(void);

extern int SerialWatchDog;

extern Adafruit_ILI9340 tft;

//extern HardwareSerial *serial;

// Ring buffer size
#define RB_BUF_SIZE		4096

#define TWI_CMD       0x7F

extern const char *SelectedACKonlyString;

#define SendNAK {if(!SerialMute) serial->write("\x15?\n\r");}
#define SendACK {if(!SerialMute) serial->write("\x06\n\r");}
//#define SendACKonly {if(!SerialMute) serial->write("\x06");}
#define SendACKonly {if(!SerialMute) serial->write(SelectedACKonlyString);}
#define SendERR {if(!SerialMute) serial->write("\x15?\n\r");}
#define SendBSY {if(!SerialMute) serial->write("\x15?\n\r");}

// The serial receiver uses Xon and Xoff to control input data from the source
#define XON   0x11
#define XOFF  0x13
#undef  EOF
#define EOF   0x1A
#define ACK   0x06
#define NAK   0x15
#define ESC   0x1B

typedef struct
{
  char  Buffer[RB_BUF_SIZE];
  int   Tail;
  int   Head;
  int   Count;
  int   Commands;
} Ring_Buffer;

enum CmdTypes
{
  CMDstr,		        // Sends a string
  CMDint,			      // Sends an int
  CMDfloat,			    // Sends a float
  CMDbool,          // Sends or receives a bool, TRUE or FALSE
  CMDbyte,          // Sends or receives a byte
  CMDfunction,		  // Calls a function with 0,1,or 2 int args
  CMDfunctionStr,		// Calls a function with pointer to str arg
  CMDfunctionLine,  // Calls a function with a full line in the ring buffer, function must get tokens
  CMDfun2int1flt,   // Calls a function with 2 int args followed by 1 float arg
  CMDfun2int1str,   // Calls a function with 2 int args followed by 1 string arg
  CMDlongStr,       // Fills the pointer the a long string, max length is defined by num args value
  CMDna
};

enum PCstates
{
  PCcmd,			// Looking for a command token
  PCarg1,			// Looking for int arg1
  PCarg2,			// Looking for int arg2
  PCarg3,			// Looking for int arg3
  PCargStr,		// Looking for string arg
  PCargLine,  // Looking for fill line, no pasring, sent as string arg 
  PCend,
  PCna
};

union functions
{
  const char *charPtr PROGMEM;
  int   *intPtr;
  float *floatPtr;
  bool  *boolPtr;
  byte  *bytePtr;
  void  (*funcVoid)();
  void  (*func1int)(int);
  void  (*func2int)(int, int);
  void  (*func1str)(char *);
  void  (*func2str)(char *, char *);
  void  (*func2int1flt)(int, int, float);
  void  (*func2int1str)(int, int, char *);
};

typedef struct
{
  const     char  		 *Cmd;
  enum	    CmdTypes	 Type;
  int   		NumArgs;
  union     functions  pointers;
} Commands;

typedef struct
{
  Commands *cmds;
  void *next;
} CommandList;

extern const Commands  OffCmdArray[];
extern CommandList CmdList;
extern Ring_Buffer  RB;
extern const char Version[] PROGMEM;

// Function prototypes
void TWIscmd(void);
void TWI1scmd(void);
void Debug(int function);
void USBpower(char *bval);
void CheckImage(char *filename);
void LoadImage(char *filename);
void SetThreadEnable(char *, char *);
void RunThreadNow(char *name);
void ThreadDetails(char *name);
void RestartAllThreads(void);
void SetThreadInterval(char *name, char *interval);
void GetThreadEnable(char *name);
void GetThreadInterval(char *name);
void ListThreads(void);
void SerialInit(void);
char *GetToken(bool ReturnComma);
char *LastToken(void);
int  ProcessCommand(void);
void GetNumChans(char *cmd);
void RB_Init(Ring_Buffer *);
int  RB_Size(Ring_Buffer *);
char RB_Put(Ring_Buffer *, char);
char RB_Get(Ring_Buffer *);
char RB_Next(Ring_Buffer *);
int  RB_Commands(Ring_Buffer *);
void PutCh(char ch);
char GetCh(void);
char PeekCh(void);
int  GetLine(Ring_Buffer *rb,char *cbuf,int maxlen);
void MacroRecord(char *filename);
void MacroStop(void);
char *MacroBuildList(const char *current);
void MacroList(void);
void MacroDelete(char *filename);
void MacroPlay(char *filename, bool optional = false);
void Mute(char *cmd);
void GetCommands(void);
void DelayCommand(int dtime);
void ReportUniqueID(void);
void TWItalk(int brd, int TWIadd);
void TWI1talk(int brd, int TWIadd);
void SetMemAddress(char *address);
void SetMemAddressOffset(char *address);
void WriteMemory(char *type, char *val);
void ReadMemory(char *type);
void SaveModule(char *Module);
void RestoreModule(char *Module);
void UpTime(void);
void Dread(int pin);
void Dwrite(char *pin, char *state);
void Dset(char *pin, char *mode);
void GetTime(void);
void SetTime(void);
void GetDate(void);
void SetDate(void);
char *TokenFromCommandLine(char expectedDel);
bool valueFromCommandLine(int *value, int ll, int ul);
bool valueFromCommandLine(float *value, float ll, float ul);
bool valueFromCommandLine(char *c, char *options);
char *UserInput(const char *message, void (*function)(void) = NULL);
int  UserInputInt(char *message, void (*function)(void) = NULL);
float UserInputFloat(const char *message, void (*function)(void) = NULL);
void GetADCgain(void);
void GetADCoffset(void);
void AdjADCgain(bool set = false);
void AdjADCgainSet(void);
void AdjADCoffset(bool set = false);
void AdjADCoffsetSet(void);
void GetDACgain(void);
void GetDACoffset(void);
void AdjDACgain(bool set = false);
void AdjDACgainSet(void);
void AdjDACoffset(bool set = false);
void AdjDACoffsetSet(void);
void GetEEPROMbufferAdd(char *cmd, char *index);
void TWIaddSet(char *module);
void TWIscan(int board);
void TWI1scan(void);
void Dump(void);
void serialRedirect(int port, int baud);
void serialAddress(int port, int baud);
void serialRedriectClose(void);

void AddToCommandList(CommandList *ncl);

// Prototypes for external functions called
void SAVEparms(void);
void RFnumber(void);
void DCbiasSet(char *chan, char *value);
void DCbiasRead(int chan);
void DCbiasReadV(int chan);
void DCbiasSetFloat(char *chan, char *value);
void DCbiasReadFloat(int chan);
void DCbiasReadMin(int chan);
void DCbiasReadMax(int chan);
void DCbiasNumber(void);
void FormatEEPROM(void);
void PowerControl(void);
void ReportSupplies(void);

void ReadEEPROMbyte(void);
void WriteEEPROMbyte(void);

bool checkChange(char *str, float *change);
bool checkChange(char *str, int *change);

#endif /* SERIAL_H_ */
