# GAACE_Script VM core (pinned copy)

`src/GAACEScript.h` and `src/GAACEScript.cpp` are copied unchanged from the GAACE_Script repository
(https://github.com/GordonAnderson/GAACE_Script), commit
`8aed0f1b133adf33a01fa8367eca5160975c85c9` (2026-11-09). MIT license, Gordon Anderson.

This is a pinned copy so upstream changes cannot change MIPS without review. To update, copy the two
files from a newer GAACE_Script commit, run that repository's native tests (`pio test -e native`),
update the commit above, and retest MIPS scripting (`MIPS_SCRIPTING_TESTPLAN.md`).

Only the VM core is used. MIPS has its own runtime (`src/MIPSScript.cpp`) in place of
`GAACEScriptRuntime`, which needs GAACE_Core's command processor, and decodes the hex payload
directly from the command line, so `GAACEScriptHex` is not needed.
