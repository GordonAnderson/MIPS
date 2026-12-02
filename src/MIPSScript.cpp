// MIPSScript: the MIPS runtime for GAACE_Script scripts. See include/MIPSScript.h,
// MIPS_SCRIPTING_PLAN.md and MIPS_SCRIPTING_TESTPLAN.md.
//
// The VM core is the pinned copy in lib/GAACE_Script. This file replaces GAACE_Script's
// GAACEScriptRuntime, which needs GAACE_Core's command processor, and keeps its command names,
// arguments and reply formats so the host compiler (gsc.py --upload) works unchanged.
//
// Memory: a slot (VM, 2 KB code buffer and thread, about 2.5 KB) is allocated on its first
// SCRIPTLOAD, SCRIPTAPPEND or SCRIPTRESTORE and released by SCRIPTFREE.
//
// Running: each slot is a thread, Script0 and Script1, started and stopped with STHRDENA and timed
// with STHRDINT. The thread only marks the script due; ScriptTask(), called from loop() after
// control.run(), runs it. So a script runs only from the top level of the main loop, never inside
// another thread, a command, table mode or a QUAD scan (those call control.run() themselves). Each
// run starts at the top of the script, variables keep their values between runs.
//
// cmd(): a script command runs through ExecuteCommand() with its own arguments and with the
// output captured, so it never touches the host's ring buffer, its partly received command or the
// command processor state. CMDfunctionLine commands read their arguments from the ring buffer;
// those are put at the front of the ring buffer, ahead of any partly received host line, and the
// host's partial token is saved and restored. While a script command runs ProcessSerial() does
// nothing, so a command that calls ProcessSerial() itself cannot run host commands in between.
#include <Arduino.h>
#include <new>
#include <malloc.h>
#include <SD.h>
#include <ThreadController.h>
#include "Variants.h"
#include "Hardware.h"
#include "Serial.h"
#include "Errors.h"
#include "Log.h"
#include "MIPSScript.h"
#include "GAACEScript.h"

namespace GS = GAACEScript;

extern ThreadController control;
extern bool SDcardPresent;
extern char Token[];
extern unsigned char Tptr;
extern bool echoMode;
Commands *FindCommand(char *Cmd2Find);
void ExecuteCommand(const Commands *cmd, int arg1, int arg2, char *args1, char *args2, float farg1);
int  freeMemory();

#define SCRIPT_TOKEN_LEN   20          // MaxToken in Serial.cpp, command and argument token size
#define SCRIPT_LINE_LEN    96          // Longest command line a script can send
#define SCRIPT_FILE_MAGIC  "MSCR"
#define SCRIPT_FILE_VER    1

// Captures a command's output for a script
class CaptureStream : public Stream
{
public:
  char    buf[72];
  uint8_t len;
  void    clear(void) { len = 0; buf[0] = 0; }
  // Interrupt code can print too (the knob messages with the display off), so the index is read
  // once and the end of the buffer can not be passed even if an interrupt writes in between
  size_t  write(uint8_t c) override
  {
    uint8_t i = len;
    if (i < sizeof(buf) - 2) { buf[i] = c; buf[i + 1] = 0; len = i + 1; }
    return 1;
  }
  using Print::write;
  int  available(void) override { return 0; }
  int  read(void) override { return -1; }
  int  peek(void) override { return -1; }
  void flush(void) override {}
};

// One script slot: the VM, its code buffer and the thread that schedules it
class ScriptSlot : public Thread
{
public:
  GS::VM     vm;
  uint8_t    code[SCRIPT_MAX_CODE_LEN];   // [codeLen:u16][code][pool], as sent by SCRIPTLOAD
  uint16_t   codeLen     = 0;
  uint16_t   totalLen    = 0;             // Bytes used in code[]
  bool       loaded      = false;
  bool       pending     = false;         // Due to run, set by the thread, cleared by ScriptTask
  uint32_t   syscallHash = 0;             // Table hash the script was compiled against, 0 = unchecked
  GS::Status lastStatus  = GS::VM_OK;
  uint32_t   nakCount    = 0;             // Script commands that were NAKed
  int        lastErr     = 0;             // Error code of the last NAKed command
  char       lastNak[24] = "";            // The last NAKed command line
  void run() override
  {
    runned();
    if (loaded && !vm.paused) pending = true;
  }
  void setRunTime(unsigned long ms) { runTime = ms; }
};

static ScriptSlot   *slots[SCRIPT_SLOTS];
static int8_t        curSlot   = -1;      // Slot whose VM is running
static bool          cmdActive = false;   // A script command is executing
static CaptureStream capture;
static uint32_t      tableHash = 0;

bool ScriptCmdActive(void) { return cmdActive; }

// Commands a script may not call: they block, wait for typed input, reset or erase, change the
// host connection, or are the script commands themselves (also every name starting SCRIPT or
// GSCRIPT, see scriptCmdDenied).
static const char *const deniedCmds[] =
{
  // Blocking, long running, or reading data from the host
  "QSCAN", "TWITALK", "TWI1TALK", "MPLAY", "MRECORD", "MSTOP", "DELAY", "ADCTRIG", "SMOD", "STBLDAT",
  "PSEGMENTS", "GET", "PUT", "LOADIMAGE", "ENTEST", "POWER", "SRADDRESS",
  // Reset or erase
  "RESET", "FORMAT", "WEEPROM", "PUTEEPROM", "LOADALL", "LOADMOD", "DEL",
  // Interactive calibration, these wait for typed input
  "CAL4P3", "CALDCBCCH", "CALDCBCUR", "CALFIL", "CALRFAPS", "CDCBCH", "CDCBCHS", "CDCBOFF",
  "FPGACAL", "RFPWLC",
  // Scripting
  "GSYSCALLS", "SAUTORUN", "GAUTORUN",
  NULL
};

static bool scriptCmdDenied(const char *name)
{
  if (strncmp(name, "SCRIPT", 6) == 0) return true;
  if (strncmp(name, "GSCRIPT", 7) == 0) return true;
  for (int i = 0; deniedCmds[i] != NULL; i++) if (strcmp(name, deniedCmds[i]) == 0) return true;
  return false;
}

// Runs a CMDfunctionLine command. Its arguments (argText, ",a,b" or "") and a newline are put at the
// front of the ring buffer, the function reads them, and anything it left is removed. The host's
// partly received data stays behind them untouched, and its partial token is restored.
static bool runLineCommand(const Commands *c, const char *argText)
{
  int len = strlen(argText) + 1;
  if (RB.Count + len > RB_BUF_SIZE - 16) return false;
  char          savedToken[SCRIPT_TOKEN_LEN];
  unsigned char savedTptr = Tptr;
  memcpy(savedToken, Token, SCRIPT_TOKEN_LEN);
  Tptr = 0;
  int h = RB.Head;
  for (int i = len - 1; i >= 0; i--)
  {
    h = (h == 0) ? RB_BUF_SIZE - 1 : h - 1;
    RB.Buffer[h] = (i == len - 1) ? '\n' : argText[i];
  }
  int start = h;
  RB.Head = h;
  RB.Count += len;
  RB.Commands++;
  c->pointers.funcVoid();
  int used = RB.Head - start;
  if (used < 0) used += RB_BUF_SIZE;
  for (int i = used; i < len; i++) RB_Get(&RB);
  memcpy(Token, savedToken, SCRIPT_TOKEN_LEN);
  Tptr = savedTptr;
  return true;
}

// Executes command c with argText (",arg,arg" or "") for a script, as ProcessCommand would, with the
// output in capture.buf. Returns the command's error code (0 if it set none), or ERR_BADARG if the
// arguments do not match the command. The host's serial port, mute, echo and error code are kept.
static int execCommand(const Commands *c, const char *argText)
{
  int   arg1 = 0, arg2 = 0, count = 0;
  float farg1 = 0;
  char  s1[SCRIPT_TOKEN_LEN] = "", s2[SCRIPT_TOKEN_LEN] = "";

  capture.clear();
  if (c->Type == CMDlongStr) return ERR_BADCMD;
  if (c->Type != CMDfunctionLine)
  {
    // Split the arguments, the same way ProcessCommand's PCarg1 to PCarg3 states do
    const char *q = argText;
    while (*q == ',')
    {
      q++;
      const char *e = strchr(q, ',');
      size_t l = e ? (size_t)(e - q) : strlen(q);
      char tok[SCRIPT_TOKEN_LEN];
      if (l > SCRIPT_TOKEN_LEN - 1) l = SCRIPT_TOKEN_LEN - 1;
      memcpy(tok, q, l);
      tok[l] = 0;
      if (count == 0) { sscanf(tok, "%d", &arg1); sscanf(tok, "%s", s1); sscanf(tok, "%f", &farg1); }
      else if (count == 1) { sscanf(tok, "%d", &arg2); sscanf(tok, "%s", s2); }
      else if (count == 2) { sscanf(tok, "%f", &farg1); sscanf(tok, "%s", s1); }
      count++;
      q = e ? e : q + strlen(q);
    }
    if (count != c->NumArgs) return ERR_BADARG;
    // A script has no strings, so a bool set takes 1 or 0
    if ((c->Type == CMDbool) && (c->NumArgs == 1))
    {
      if (strcmp(s1, "1") == 0) strcpy(s1, "TRUE");
      else if (strcmp(s1, "0") == 0) strcpy(s1, "FALSE");
    }
  }
  Stream     *savedSerial = serial;
  bool        savedMute   = SerialMute;
  bool        savedEcho   = echoMode;
  int         savedErr    = ErrorCode;
  const char *savedAck    = SelectedACKonlyString;
  serial     = &capture;
  SerialMute = false;
  echoMode   = false;
  ErrorCode  = 0;
  SelectedACKonlyString = "\x06";
  cmdActive  = true;
  RecordCommand(c->Cmd);
  int err = 0;
  if (c->Type == CMDfunctionLine) { if (!runLineCommand(c, argText)) err = ERR_INTERNAL; }
  else ExecuteCommand(c, arg1, arg2, s1, s2, farg1);
  if (err == 0) err = ErrorCode;
  cmdActive  = false;
  serial     = savedSerial;
  SerialMute = savedMute;
  echoMode   = savedEcho;
  ErrorCode  = savedErr;
  SelectedACKonlyString = savedAck;
  return err;
}

// True if s, after spaces, is word followed by the end or a non alphanumeric character
static bool replyIsWord(const char *s, const char *word)
{
  while (*s == ' ' || *s == '\t') s++;
  for (; *word != 0; s++, word++) if (toupper((unsigned char)*s) != *word) return false;
  return !isalnum((unsigned char)*s);
}

// Converts the captured reply the way GAACE_Script's cmd() does: ACK and a number gives the number,
// a bare ACK gives 1, TRUE/FALSE give 1/0, a NAK or no reply gives 0. For wantFloat the result is a
// float32 bit pattern. acked is set false for a NAK or no reply.
static int32_t parseReply(bool wantFloat, bool *acked)
{
  const char *r = capture.buf;
  while (*r && *r != 0x06 && *r != 0x15) r++;
  *acked = (*r == 0x06);
  if (!*acked) return 0;
  const char *v = r + 1;
  while (*v == ' ' || *v == '\t') v++;
  int boolVal = -1;
  if ((*v == 0) || (*v == '\r') || (*v == '\n')) boolVal = 1;
  else if (replyIsWord(r + 1, "TRUE")) boolVal = 1;
  else if (replyIsWord(r + 1, "FALSE")) boolVal = 0;
  if (wantFloat)
  {
    float   f = (boolVal >= 0) ? (float)boolVal : (float)atof(v);
    int32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    return bits;
  }
  if (boolVal >= 0) return boolVal;
  return (int32_t)atoi(v);
}

static void noteNak(const char *name, const char *argText, int err)
{
  if ((curSlot < 0) || (slots[curSlot] == NULL)) return;
  ScriptSlot *s = slots[curSlot];
  s->nakCount++;
  s->lastErr = err;
  snprintf(s->lastNak, sizeof(s->lastNak), "%s%s", name, argText);
}

// Runs command c (found by name if c is NULL) for the running script and returns its reply as cmd()
// or cmdf() would
static int32_t scriptCommand(const Commands *c, const char *name, const char *argText, bool wantFloat)
{
  if (scriptCmdDenied(name)) { noteNak(name, argText, ERR_BADCMD); return 0; }
  if (c == NULL) c = FindCommand((char *)name);
  if (c == NULL) { noteNak(name, argText, ERR_BADCMD); return 0; }
  int     err = execCommand(c, argText);
  bool    acked;
  int32_t result = parseReply(wantFloat, &acked);
  if (!acked) noteNak(name, argText, err);
  return result;
}

// The cmd() / cmdf() bridge. The name may carry fixed leading arguments, for example
// cmd("SDIO,A", 1) sends SDIO,A,1, because a script cannot pass strings.
static int32_t cmdBridge(const char *name, int32_t *args, uint8_t argc, bool wantFloat, uint16_t floatMask)
{
  char line[SCRIPT_LINE_LEN];
  int  len = snprintf(line, sizeof(line), "%s", name);
  for (uint8_t i = 0; (i < argc) && (len < (int)sizeof(line) - 1); i++)
  {
    if ((i < 16) && (floatMask & (1u << i)))
    {
      float f;
      memcpy(&f, &args[i], sizeof(f));
      len += snprintf(line + len, sizeof(line) - len, ",%.7g", (double)f);
    }
    else len += snprintf(line + len, sizeof(line) - len, ",%d", (int)args[i]);
  }
  if (len >= (int)sizeof(line)) len = sizeof(line) - 1;
  char cmdName[SCRIPT_TOKEN_LEN];
  const char *comma = strchr(line, ',');
  size_t n = comma ? (size_t)(comma - line) : strlen(line);
  if ((n == 0) || (n >= sizeof(cmdName))) { noteNak(line, "", ERR_BADCMD); return 0; }
  memcpy(cmdName, line, n);
  cmdName[n] = 0;
  return scriptCommand(NULL, cmdName, comma ? comma : "", wantFloat);
}

// Syscalls. Readbacks run the same command a host would use, found once and kept, so they use its
// channel checks and module differences without the command name lookup each time.
static int32_t sysCommand(const Commands **cache, const char *name, const char *argText, bool wantFloat)
{
  if (*cache == NULL) *cache = FindCommand((char *)name);
  return scriptCommand(*cache, name, argText, wantFloat);
}

static int32_t sysChannel(const Commands **cache, const char *name, int32_t ch, bool wantFloat)
{
  char argText[16];
  sprintf(argText, ",%d", (int)ch);
  return sysCommand(cache, name, argText, wantFloat);
}

static int32_t sys_millis(int32_t *args, uint8_t argc) { return (int32_t)millis(); }

static int32_t sys_adc_read(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  return sysChannel(&c, "ADC", args[0], false);
}

// Digital IO channel 0 to 23 is A to X, inputs are 16 (Q) to 23 (X)
static int32_t sys_dio_read(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  if ((args[0] < 0) || (args[0] > 23)) { noteNak("GDIO", "", ERR_BADARG); return 0; }
  char argText[4] = {',', (char)('A' + args[0]), 0, 0};
  return sysCommand(&c, "GDIO", argText, false);
}

// Digital output channel 0 to 15 is A to P, level 0 or 1. Returns 1 if it was set.
static int32_t sys_dio_write(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  if ((args[0] < 0) || (args[0] > 15)) { noteNak("SDIO", "", ERR_BADARG); return 0; }
  char argText[6] = {',', (char)('A' + args[0]), ',', (char)(args[1] ? '1' : '0'), 0, 0};
  return sysCommand(&c, "SDIO", argText, false);
}

// DC bias channel setpoint, volts (GDCB). The readback is GDCBV, use cmdf("GDCBV", ch)
static int32_t sys_dcb_read(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  return sysChannel(&c, "GDCB", args[0], true);
}

// Sets a DC bias channel setpoint, volts (SDCB). Returns 1 if set, 0 if NAKed.
// Syscall arguments carry no type, so an int value (dcb_write(1, 5)) arrives as an int bit pattern.
// A real voltage is never a denormal or NaN, so a float exponent of all zeros or all ones means
// an int: ints from -8388608 to 8388607 all fall there.
static int32_t sys_dcb_write(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  uint32_t bits = (uint32_t)args[1];
  uint32_t exponent = (bits >> 23) & 0xFF;
  float    v;
  if ((exponent == 0) || (exponent == 0xFF)) v = (float)args[1];
  else memcpy(&v, &args[1], sizeof(v));
  char argText[32];
  sprintf(argText, ",%d,%.7g", (int)args[0], (double)v);
  return sysCommand(&c, "SDCB", argText, false);
}

static int32_t sys_rf_vpp_p(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  return sysChannel(&c, "GRFPPVP", args[0], true);
}

static int32_t sys_rf_vpp_n(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  return sysChannel(&c, "GRFPPVN", args[0], true);
}

static int32_t sys_esi_read(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  return sysChannel(&c, "GHVV", args[0], true);
}

static int32_t sys_esi_current(int32_t *args, uint8_t argc)
{
  static const Commands *c = NULL;
  return sysChannel(&c, "GHVI", args[0], true);
}

// Prints SCRIPT<slot>,<value> to the host
static int32_t sys_print_int(int32_t *args, uint8_t argc)
{
  if (SerialMute) return 0;
  char buf[32];
  sprintf(buf, "SCRIPT%d,%ld", (int)curSlot, (long)args[0]);
  serial->println(buf);
  return 0;
}

static int32_t sys_print_float(int32_t *args, uint8_t argc)
{
  if (SerialMute) return 0;
  float f;
  memcpy(&f, &args[0], sizeof(f));
  char buf[40];
  sprintf(buf, "SCRIPT%d,%.7g", (int)curSlot, (double)f);
  serial->println(buf);
  return 0;
}

// The syscall table. A syscall's id is its index, append new ones at the end only: inserting,
// removing or reordering changes the table hash and scripts compiled before are refused.
static const GS::SyscallDesc syscallTable[] =
{
  {"millis",      sys_millis,      0, false},   // 0  mS since power up
  {"adc_read",    sys_adc_read,    1, false},   // 1  controller ADC channel 0 to 3, counts
  {"dio_read",    sys_dio_read,    1, false},   // 2  digital IO 0 to 23 (A to X), 0 or 1
  {"dio_write",   sys_dio_write,   2, false},   // 3  digital output 0 to 15 (A to P), level
  {"dcb_read",    sys_dcb_read,    1, true },   // 4  DC bias channel setpoint, volts
  {"rf_vpp_p",    sys_rf_vpp_p,    1, true },   // 5  RF channel positive phase level, Vp-p
  {"rf_vpp_n",    sys_rf_vpp_n,    1, true },   // 6  RF channel negative phase level, Vp-p
  {"esi_read",    sys_esi_read,    1, true },   // 7  ESI channel readback, volts
  {"esi_current", sys_esi_current, 1, true },   // 8  ESI channel current, mA
  {"print_int",   sys_print_int,   1, false},   // 9  print SCRIPT<slot>,<int> to the host
  {"print_float", sys_print_float, 1, false},   // 10 print SCRIPT<slot>,<float> to the host
  {"dcb_write",   sys_dcb_write,   2, false},   // 11 set DC bias channel setpoint, ch,volts. 1 if set
};
#define NUM_SYSCALLS ((uint8_t)(sizeof(syscallTable) / sizeof(syscallTable[0])))

// Slot memory

static ScriptSlot *allocSlot(int i)
{
  if (slots[i] != NULL) return slots[i];
  void *mem = malloc(sizeof(ScriptSlot));
  if (mem == NULL) return NULL;
  ScriptSlot *s = new (mem) ScriptSlot();
  char name[10];
  sprintf(name, "Script%d", i);
  s->setName(name);
  s->setInterval(1000);
  s->enabled = false;
  GS::vmSetCmdBridge(s->vm, cmdBridge);
  for (uint8_t k = 0; k < NUM_SYSCALLS; k++) GS::vmRegisterSyscall(s->vm, syscallTable[k].fn);
  if (!control.add(s))
  {
    s->~ScriptSlot();
    free(mem);
    return NULL;
  }
  slots[i] = s;
  return s;
}

static void freeSlot(int i)
{
  if (slots[i] == NULL) return;
  ScriptSlot *s = slots[i];
  slots[i] = NULL;
  control.remove(s);
  s->~ScriptSlot();
  free(s);
}

// Validates the [codeLen][code][pool] payload in code[0..totalLen) and readies the VM. Leaves the
// slot stopped, it is started with STHRDENA.
static bool finalizeSlot(ScriptSlot *s, int totalLen, uint32_t hash)
{
  if ((totalLen < 2) || (totalLen > SCRIPT_MAX_CODE_LEN)) return false;
  uint16_t codeLen = (uint16_t)(s->code[0] | (s->code[1] << 8));
  if (codeLen > totalLen - 2) return false;
  s->codeLen  = codeLen;
  s->totalLen = totalLen;
  GS::vmInit(s->vm, s->code + 2, codeLen);
  GS::vmSetPool(s->vm, s->code + 2 + codeLen, totalLen - 2 - codeLen);
  s->syscallHash = hash;
  s->loaded      = true;
  s->enabled     = false;
  s->pending     = false;
  s->setNextRunTime(millis());            // Runs as soon as it is enabled
  s->lastStatus  = GS::VM_OK;
  s->nakCount    = 0;
  s->lastErr     = 0;
  s->lastNak[0]  = 0;
  return true;
}

// Runs the scripts that are due, see the file header
void ScriptTask(void)
{
  for (int i = 0; i < SCRIPT_SLOTS; i++)
  {
    ScriptSlot *s = slots[i];
    if ((s == NULL) || !s->pending) continue;
    s->pending = false;
    if (!s->loaded || !s->enabled) continue;
    curSlot = i;
    unsigned long t0 = millis();
    s->vm.pc = 0;
    s->vm.sp = 0;
    s->lastStatus = GS::vmRun(s->vm, SCRIPT_MAX_STEPS);
    s->setRunTime(millis() - t0);
    curSlot = -1;
  }
}

// Command line argument readers for the CMDfunctionLine commands

// Removes the rest of the command line, through its terminator
static void flushLine(void)
{
  while (true)
  {
    char ch = RB_Get(&RB);
    if ((ch == (char)0xFF) || (ch == '\n') || (ch == ';')) break;
  }
  Tptr = 0;
}

// Reads ",<int>". False if it is missing or not a whole number.
static bool lineInt(int *v)
{
  char *t = TokenFromCommandLine(',');
  if (t == NULL) return false;
  char *e;
  long  x = strtol(t, &e, 10);
  if ((e == t) || (*e != 0)) return false;
  *v = (int)x;
  return true;
}

static int hexValue(char ch)
{
  if ((ch >= '0') && (ch <= '9')) return ch - '0';
  if ((ch >= 'A') && (ch <= 'F')) return ch - 'A' + 10;
  if ((ch >= 'a') && (ch <= 'f')) return ch - 'a' + 10;
  return -1;
}

// Reads ",<hex>" directly from the ring buffer, it can be longer than a token, and decodes it into
// dst. Returns the number of bytes, or -1 if it is missing, has an odd length or a bad character,
// or is over max bytes.
static int lineHex(uint8_t *dst, int max)
{
  if (RB_Next(&RB) != ',') return -1;
  RB_Get(&RB);
  int  n = 0, nib = -1;
  bool ok = true;
  while (true)
  {
    char ch = RB_Next(&RB);
    if ((ch == (char)0xFF) || (ch == ',') || (ch == '\n') || (ch == ';')) break;
    RB_Get(&RB);
    int v = hexValue(ch);
    if (v < 0) { ok = false; continue; }
    if (nib < 0) { nib = v; continue; }
    if (n < max) dst[n] = (uint8_t)((nib << 4) | v);
    else ok = false;
    n++;
    nib = -1;
  }
  if ((nib >= 0) || (n == 0)) ok = false;
  return ok ? n : -1;
}

// Reads the optional ",<hash>" (8 hex digits). With none hash is 0 (unchecked). False if it is
// malformed or does not match this firmware's syscall table.
static bool lineHash(uint32_t *hash)
{
  *hash = 0;
  if (RB_Next(&RB) != ',') return true;
  char *t = TokenFromCommandLine(',');
  if (t == NULL) return false;
  char *e;
  unsigned long v = strtoul(t, &e, 16);
  if ((e == t) || (*e != 0) || (strlen(t) > 8) || (v == 0)) return false;
  if ((uint32_t)v != tableHash) return false;
  *hash = (uint32_t)v;
  return true;
}

static bool validSlot(int slot) { return (slot >= 0) && (slot < SCRIPT_SLOTS); }

// Command handlers

// SCRIPTLOAD,<slot>,<hex>[,<hash>]
static void cmdScriptLoad(void)
{
  int slot;
  if (!lineInt(&slot) || !validSlot(slot)) { flushLine(); BADARG; }
  bool isNew = (slots[slot] == NULL);
  ScriptSlot *s = allocSlot(slot);
  if (s == NULL) { flushLine(); ERR(ERR_CANTALLOCATE); }
  s->loaded  = false;
  s->pending = false;
  int n = lineHex(s->code, SCRIPT_MAX_CODE_LEN);
  uint32_t hash;
  bool hashOK = (n > 0) && lineHash(&hash);
  flushLine();
  if (!hashOK || !finalizeSlot(s, n, hash))
  {
    if (isNew) freeSlot(slot);
    BADARG;
  }
  SendACK;
}

// SCRIPTAPPEND,<slot>,<offset>,<hexchunk>
static void cmdScriptAppend(void)
{
  int slot, offset;
  if (!lineInt(&slot) || !validSlot(slot)) { flushLine(); BADARG; }
  if (!lineInt(&offset) || (offset < 0) || (offset >= SCRIPT_MAX_CODE_LEN)) { flushLine(); BADARG; }
  ScriptSlot *s = allocSlot(slot);
  if (s == NULL) { flushLine(); ERR(ERR_CANTALLOCATE); }
  s->loaded  = false;
  s->pending = false;
  int n = lineHex(s->code + offset, SCRIPT_MAX_CODE_LEN - offset);
  flushLine();
  if (n <= 0) BADARG;
  SendACK;
}

// SCRIPTCOMMIT,<slot>,<totalLen>[,<hash>]
static void cmdScriptCommit(void)
{
  int slot, totalLen;
  uint32_t hash;
  if (!lineInt(&slot) || !validSlot(slot)) { flushLine(); BADARG; }
  if (!lineInt(&totalLen) || !lineHash(&hash)) { flushLine(); BADARG; }
  flushLine();
  if (slots[slot] == NULL) BADARG;
  if (!finalizeSlot(slots[slot], totalLen, hash)) BADARG;
  SendACK;
}

// GSCRIPTLIMITS, slots,maxCodeLen,stackSize,varSlots,maxSyscalls
static void cmdScriptLimits(void)
{
  char buf[40];
  SendACKonly;
  if (SerialMute) return;
  sprintf(buf, "%d,%d,%d,%d,%d", SCRIPT_SLOTS, SCRIPT_MAX_CODE_LEN, GS::STACK_SIZE, GS::VAR_SLOTS, GS::MAX_SYSCALLS);
  serial->println(buf);
}

// GSYSCALLS, count,hash then index,name,argc,int|float per syscall
static void cmdSyscalls(void)
{
  char buf[48];
  SendACKonly;
  if (SerialMute) return;
  sprintf(buf, "%d,%08lX", NUM_SYSCALLS, (unsigned long)tableHash);
  serial->println(buf);
  for (int i = 0; i < NUM_SYSCALLS; i++)
  {
    sprintf(buf, "%d,%s,%d,%s", i, syscallTable[i].name, syscallTable[i].argc, syscallTable[i].returnsFloat ? "float" : "int");
    serial->println(buf);
  }
}

// GSCRIPTST,<slot>, loaded(TRUE|FALSE),lastStatus
static void cmdScriptStatus(int slot)
{
  if (!validSlot(slot)) BADARG;
  ScriptSlot *s = slots[slot];
  SendACKonly;
  if (SerialMute) return;
  serial->print(((s != NULL) && s->loaded) ? "TRUE," : "FALSE,");
  serial->println((s != NULL) ? (int)s->lastStatus : 0);
}

// GSCRIPTVAR,<slot>,<var>, a variable as int,float
static void cmdScriptVar(int slot, int var)
{
  if (!validSlot(slot) || (slots[slot] == NULL) || (var < 0) || (var >= GS::VAR_SLOTS)) BADARG;
  int32_t bits = slots[slot]->vm.vars[var];
  float   f;
  memcpy(&f, &bits, sizeof(f));
  char buf[48];
  sprintf(buf, "%ld,%.7g", (long)bits, (double)f);
  SendACKonly;
  if (!SerialMute) serial->println(buf);
}

// GSCRIPTERR,<slot>, NAKed command count,last error code,last NAKed command
static void cmdScriptErr(int slot)
{
  if (!validSlot(slot)) BADARG;
  ScriptSlot *s = slots[slot];
  char buf[48];
  if (s == NULL) strcpy(buf, "0,0,");
  else sprintf(buf, "%lu,%d,%s", (unsigned long)s->nakCount, s->lastErr, s->lastNak);
  SendACKonly;
  if (!SerialMute) serial->println(buf);
}

// SCRIPTSTOP, stops every script
static void cmdScriptStop(void)
{
  for (int i = 0; i < SCRIPT_SLOTS; i++)
  {
    if (slots[i] == NULL) continue;
    slots[i]->enabled = false;
    slots[i]->pending = false;
  }
  SendACK;
}

// SCRIPTFREE,<slot>, stops the script and releases the slot's memory
static void cmdScriptFree(int slot)
{
  if (!validSlot(slot)) BADARG;
  freeSlot(slot);
  SendACK;
}

// GFREEMEM, free RAM in bytes: the space between the heap and the stack plus the freed blocks
// inside the heap (memory released by SCRIPTFREE returns there)
static void cmdFreeMem(void)
{
  struct mallinfo mi = mallinfo();
  SendACKonly;
  if (!SerialMute) serial->println(freeMemory() + (int)mi.fordblks);
}

// SD card persistence. SCRIPT<n>.BIN holds a header and the payload, SCRIPT<n>.RUN marks autorun.

typedef struct
{
  char     magic[4];        // "MSCR"
  uint8_t  version;
  uint8_t  reserved[3];
  uint32_t syscallHash;     // 0 = unchecked
  uint32_t intervalMs;      // Thread interval
  uint16_t payloadLen;      // Bytes of [codeLen][code][pool] that follow
  uint16_t reserved2;
} ScriptFileHeader;

static void scriptFileName(int slot, const char *ext, char *buf) { sprintf(buf, "SCRIPT%d.%s", slot, ext); }

// Returns 0 or an error code
static int saveSlot(int slot)
{
  ScriptSlot *s = slots[slot];
  if ((s == NULL) || !s->loaded) return ERR_BADARG;
  if (!SDcardPresent) return ERR_NOSDCARD;
  ScriptFileHeader h;
  memset(&h, 0, sizeof(h));
  memcpy(h.magic, SCRIPT_FILE_MAGIC, 4);
  h.version     = SCRIPT_FILE_VER;
  h.syscallHash = s->syscallHash;
  h.intervalMs  = (uint32_t)s->getInterval();
  h.payloadLen  = s->totalLen;
  char name[16];
  scriptFileName(slot, "BIN", name);
  SD.begin(_sdcs);
  SD.remove(name);
  File f = SD.open(name, FILE_WRITE);
  if (!f) return ERR_CANTCREATEFILE;
  size_t n = f.write((uint8_t *)&h, sizeof(h));
  n += f.write(s->code, s->totalLen);
  f.close();
  if (n != sizeof(h) + s->totalLen) return ERR_CANTCREATEFILE;
  return 0;
}

// Loads a saved slot, leaving it stopped. Returns 0 or an error code. A script saved against a
// different syscall table is refused with ERR_BADARG: recompile and reload it.
static int restoreSlot(int slot)
{
  if (!SDcardPresent) return ERR_NOSDCARD;
  char name[16];
  scriptFileName(slot, "BIN", name);
  SD.begin(_sdcs);
  File f = SD.open(name, FILE_READ);
  if (!f) return ERR_CANTOPENFILE;
  ScriptFileHeader h;
  int  err = 0;
  if (f.read((uint8_t *)&h, sizeof(h)) != (int)sizeof(h)) err = ERR_READINGSD;
  else if ((memcmp(h.magic, SCRIPT_FILE_MAGIC, 4) != 0) || (h.version < 1)) err = ERR_READINGSD;
  else if ((h.payloadLen < 2) || (h.payloadLen > SCRIPT_MAX_CODE_LEN)) err = ERR_READINGSD;
  else if ((uint32_t)f.size() != sizeof(h) + h.payloadLen) err = ERR_READINGSD;
  else if ((h.syscallHash != 0) && (h.syscallHash != tableHash)) err = ERR_BADARG;
  if (err) { f.close(); return err; }
  bool isNew = (slots[slot] == NULL);
  ScriptSlot *s = allocSlot(slot);
  if (s == NULL) { f.close(); return ERR_CANTALLOCATE; }
  s->loaded  = false;
  s->pending = false;
  int n = f.read(s->code, h.payloadLen);
  f.close();
  if ((n != h.payloadLen) || !finalizeSlot(s, h.payloadLen, h.syscallHash))
  {
    if (isNew) freeSlot(slot);
    return ERR_READINGSD;
  }
  uint32_t ms = h.intervalMs;
  if (ms < 1) ms = 1;
  if (ms > 3600000) ms = 3600000;
  s->setInterval(ms);
  return 0;
}

// SCRIPTSAVE,<slot>
static void cmdScriptSave(int slot)
{
  if (!validSlot(slot)) BADARG;
  int err = saveSlot(slot);
  if (err) ERR(err);
  SendACK;
}

// SCRIPTRESTORE,<slot>
static void cmdScriptRestore(int slot)
{
  if (!validSlot(slot)) BADARG;
  int err = restoreSlot(slot);
  if (err) ERR(err);
  SendACK;
}

// SCRIPTERASE,<slot>, deletes the saved copy and its autorun mark, the loaded script is kept
static void cmdScriptErase(int slot)
{
  if (!validSlot(slot)) BADARG;
  if (!SDcardPresent) ERR(ERR_NOSDCARD);
  char name[16];
  SD.begin(_sdcs);
  scriptFileName(slot, "RUN", name);
  SD.remove(name);
  scriptFileName(slot, "BIN", name);
  SD.remove(name);
  SendACK;
}

static bool slotFromString(const char *str, int *slot)
{
  char *e;
  long  v = strtol(str, &e, 10);
  if ((e == str) || (*e != 0) || !validSlot((int)v)) return false;
  *slot = (int)v;
  return true;
}

// SAUTORUN,<slot>,TRUE|FALSE, load and start the saved script at power up
static void cmdSetAutorun(char *slotStr, char *state)
{
  int slot;
  if (!slotFromString(slotStr, &slot)) BADARG;
  if ((strcmp(state, "TRUE") != 0) && (strcmp(state, "FALSE") != 0)) BADARG;
  if (!SDcardPresent) ERR(ERR_NOSDCARD);
  char bin[16], run[16];
  scriptFileName(slot, "BIN", bin);
  scriptFileName(slot, "RUN", run);
  SD.begin(_sdcs);
  SD.remove(run);
  if (strcmp(state, "TRUE") == 0)
  {
    if (!SD.exists(bin)) ERR(ERR_CANTOPENFILE);
    File f = SD.open(run, FILE_WRITE);
    if (!f) ERR(ERR_CANTCREATEFILE);
    f.write('1');
    f.close();
  }
  SendACK;
}

// GAUTORUN,<slot>
static void cmdGetAutorun(int slot)
{
  if (!validSlot(slot)) BADARG;
  bool on = false;
  if (SDcardPresent)
  {
    char bin[16], run[16];
    scriptFileName(slot, "BIN", bin);
    scriptFileName(slot, "RUN", run);
    SD.begin(_sdcs);
    on = SD.exists(run) && SD.exists(bin);
  }
  SendACKonly;
  if (!SerialMute) serial->println(on ? "TRUE" : "FALSE");
}

void ScriptAutorun(void)
{
  if (!SDcardPresent) return;
  for (int slot = 0; slot < SCRIPT_SLOTS; slot++)
  {
    char bin[16], run[16];
    scriptFileName(slot, "BIN", bin);
    scriptFileName(slot, "RUN", run);
    SD.begin(_sdcs);
    if (!SD.exists(run) || !SD.exists(bin)) continue;
    if (PBheldAtStartup)
    {
      LogMessage("Script autorun skipped, knob held at power up.");
      continue;
    }
    if (restoreSlot(slot) != 0)
    {
      LogMessage("Script autorun failed, could not load the saved script.");
      continue;
    }
    slots[slot]->enabled = true;
  }
}

const Commands ScriptCmdArray[] =
{
// Start of command block
//
// Scripting commands, see the scripting chapter of the MIPS manual. Scripts are compiled on the PC
// with gsc.py. A slot's memory is allocated when a script is loaded into it, SCRIPTFREE releases it.
// Start, stop and timing use the thread commands: STHRDENA,Script0,TRUE and STHRDINT,Script0,mS.
//
  {"SCRIPTLOAD",    CMDfunctionLine, 0, (char *)cmdScriptLoad},      // Load a compiled script, slot,hex[,hash]. The slot is left stopped
  {"SCRIPTAPPEND",  CMDfunctionLine, 0, (char *)cmdScriptAppend},    // Write part of a script, slot,offset,hex. Finish with SCRIPTCOMMIT
  {"SCRIPTCOMMIT",  CMDfunctionLine, 0, (char *)cmdScriptCommit},    // Finish a script sent with SCRIPTAPPEND, slot,total bytes[,hash]
  {"GSCRIPTLIMITS", CMDfunction,     0, (char *)cmdScriptLimits},    // Returns slots,max bytes per slot,stack size,variables,max syscalls
  {"GSYSCALLS",     CMDfunction,     0, (char *)cmdSyscalls},        // Returns count,hash then index,name,argc,int|float per syscall
  {"GSCRIPTST",     CMDfunction,     1, (char *)cmdScriptStatus},    // Returns a slot's loaded (TRUE|FALSE),last VM status (1 = finished OK)
  {"GSCRIPTVAR",    CMDfunction,     2, (char *)cmdScriptVar},       // Returns a script variable as int,float, slot,variable
  {"GSCRIPTERR",    CMDfunction,     1, (char *)cmdScriptErr},       // Returns NAKed command count,last error code,last NAKed command for a slot
  {"SCRIPTSTOP",    CMDfunction,     0, (char *)cmdScriptStop},      // Stop all scripts
  {"SCRIPTFREE",    CMDfunction,     1, (char *)cmdScriptFree},      // Stop a slot's script and release its memory, slot
  {"SCRIPTSAVE",    CMDfunction,     1, (char *)cmdScriptSave},      // Save a slot's script and interval to the SD card, SCRIPT<slot>.BIN
  {"SCRIPTRESTORE", CMDfunction,     1, (char *)cmdScriptRestore},   // Load a slot's script from the SD card, left stopped
  {"SCRIPTERASE",   CMDfunction,     1, (char *)cmdScriptErase},     // Delete a slot's saved script and autorun from the SD card
  {"SAUTORUN",      CMDfunctionStr,  2, (char *)cmdSetAutorun},      // Load and start a slot's saved script at power up, slot,TRUE|FALSE. Hold the knob at power up to skip
  {"GAUTORUN",      CMDfunction,     1, (char *)cmdGetAutorun},      // Returns TRUE if the slot's saved script runs at power up
  {"GFREEMEM",      CMDfunction,     0, (char *)cmdFreeMem},         // Returns the free RAM in bytes, between the heap and stack plus freed heap blocks
// End of table marker
  {0}
};

static CommandList ScriptCmdList = {(Commands *)ScriptCmdArray, NULL};

void ScriptInit(void)
{
  static bool done = false;
  if (done) return;
  done = true;
  tableHash = GS::syscallTableHash(syscallTable, NUM_SYSCALLS);
  AddToCommandList(&ScriptCmdList);
}
