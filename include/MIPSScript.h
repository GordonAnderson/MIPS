// MIPSScript: runs GAACE_Script bytecode scripts on the MIPS controller. See MIPS_SCRIPTING_PLAN.md
// and MIPS_SCRIPTING_TESTPLAN.md.
//
// Memory is allocated only when scripting is used. A script slot (its VM, code buffer and thread)
// is allocated by the first SCRIPTLOAD, SCRIPTAPPEND or SCRIPTRESTORE to it, and released by
// SCRIPTFREE. With no slot in use scripting costs a few bytes of RAM.
#ifndef MIPSSCRIPT_H_
#define MIPSSCRIPT_H_

#include <stdint.h>

#define SCRIPT_SLOTS         2       // Number of script slots, threads Script0 and Script1
#define SCRIPT_MAX_CODE_LEN  2048    // Payload bytes per slot: 2 byte length, code and string pool
#define SCRIPT_MAX_STEPS     500     // VM steps per run, a script must finish (HALT) within this

// Adds the script commands to the command processor, call once in setup()
void ScriptInit(void);
// Runs the scripts that are due. Call from loop() after control.run(), never from a thread or a
// command, so a script command never runs in the middle of another command or thread.
void ScriptTask(void);
// Loads and starts the slots saved with autorun on (SAUTORUN), call at the end of setup(). Skipped
// if the front panel knob was held down at power up (safe boot).
void ScriptAutorun(void);
// True while a script command is executing. ProcessSerial() does nothing while this is true, so
// host commands wait until the script command is finished.
bool ScriptCmdActive(void);

// Set in Signon() when the knob is held down at power up
extern bool PBheldAtStartup;

#endif
