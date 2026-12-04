#!/usr/bin/env python3
# QSCAN pause test for MIPS scripting (MIPS_SCRIPTING_TESTPLAN.md, item 5).
#
# Checks that a running script does not run while QSCAN blocks the main loop, resumes after
# it, and does not change the scan time.
#
#   python3 qscan_pause.py <port> <module> <start m/z> <stop m/z> [step] [dwell ms]
#
# Before running: the RF QUAD module must be set up and enabled by the operator (SRFAENA,<module>,ON)
# at a level that is safe for the connected load, and main power must be on. This script never
# turns the RF on. The m/z range must lie inside the module's mass calibration and its
# SRFAMZMIN/SRFAMZMAX limits. Keep the scan short: (stop - start) / step points at dwell ms each.
#
# What it changes and puts back: the QUAD scan settings (start, stop, step, dwell, number of
# scans, ADC acquire, framing) are read first and restored at the end; script slot 0 is loaded
# and freed. It stops if slot 0 already holds a script.
#
# gsc.py is found at ../../../GAACE_Script/tools/gsc.py (GAACE_Script cloned next to MIPS), or
# set GSC=/path/to/gsc.py. Needs pyserial.
import os, re, subprocess, sys, time
from mipsio import open_port, show, xfer, value, wait_reply

if len(sys.argv) < 5:
    print(__doc__ if __doc__ else 'usage: qscan_pause.py <port> <module> <start> <stop> [step] [dwell]')
    sys.exit(1)
port, mod, start, stop = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
step = sys.argv[5] if len(sys.argv) > 5 else '1'
dwell = sys.argv[6] if len(sys.argv) > 6 else '10'
here = os.path.dirname(os.path.abspath(__file__))
gsc = os.environ.get('GSC', os.path.join(here, '..', '..', '..', 'GAACE_Script', 'tools', 'gsc.py'))
if not os.path.exists(gsc):
    sys.exit('gsc.py not found at ' + gsc + ' (set GSC=/path/to/gsc.py)')

s = open_port(port)
def q(c, w=0.4):
    r = show(xfer(s, c, w))
    print(f'  {c:28s} {r}')
    return r

print('Firmware:', value(s, 'GVER'))
power = value(s, 'ISPWR')
rf = value(s, f'GRFAENA,{mod}')
st = value(s, 'GSCRIPTST,0')
print(f'Main power {power}, RF QUAD {mod} enable {rf}, script slot 0 {st}')
if st is None:
    sys.exit('GSCRIPTST NAKed: firmware without scripting?')
if st.startswith('TRUE'):
    sys.exit('Script slot 0 already holds a script; free it (SCRIPTFREE,0) if it is not needed, then run again.')
if rf != 'ON' or power != 'ON':
    sys.exit('Turn main power on and enable the RF QUAD (SRFAENA,%s,ON) at a safe level first.' % mod)

# Save the scan settings
names = ['QSSTRT', 'QSSTOP', 'QSSTEP', 'QSDWELL', 'QSNUM', 'QSADCENA', 'QSFRAME']
saved = {n: value(s, f'G{n},{mod}') for n in names}
print('Saved scan settings:', saved)
if None in saved.values():
    sys.exit('Could not read every scan setting; nothing changed.')

def restore():
    print('Restoring the scan settings')
    for n in names:
        q(f'S{n},{mod},{saved[n]}')

def run_scan(label):
    # QSCAN with no acquisition and no framing sends only an ACK; a GVER sent behind it is
    # answered when the scan finishes, so the time to that reply is the scan time.
    s.reset_input_buffer()
    s.write(f'QSCAN,{mod}\n'.encode())
    secs, txt = wait_reply(s, 'GVER', 120)
    if secs is None or '<NAK>' in txt:
        print(f'  {label}: QSCAN failed: {txt}   GERR {value(s, "GERR")}')
        return None
    print(f'  {label}: scan time {secs:.3f} s')
    return secs

ok = True
try:
    for c in [f'SQSSTRT,{mod},{start}', f'SQSSTOP,{mod},{stop}', f'SQSSTEP,{mod},{step}', f'SQSDWELL,{mod},{dwell}',
              f'SQSNUM,{mod},1', f'SQSADCENA,{mod},FALSE', f'SQSFRAME,{mod},NONE']:
        if '<ACK>' not in q(c):
            raise SystemExit('Scan setting refused, check the m/z range and step')

    print('Loading the test script into slot 0')
    s.close()
    r = subprocess.run([sys.executable, gsc, os.path.join(here, 'qscan_pause.gs'), '--upload', port, '--slot', '0'],
                       capture_output=True, text=True)
    print('  ' + (r.stdout + r.stderr).strip().replace('\n', '\n  '))
    s = open_port(port)
    if 'OK' not in r.stdout:
        raise SystemExit('Upload failed')

    print('Scan with no script running')
    t0 = run_scan('no script')
    q('STHRDINT,Script0,10')
    q('STHRDENA,Script0,TRUE')
    time.sleep(3)
    runs0 = int(value(s, 'GSCRIPTVAR,0,0').split(',')[0])
    gap0 = int(value(s, 'GSCRIPTVAR,0,2').split(',')[0])
    print(f'Script running every 10 ms: {runs0} runs in about 3 s, longest gap {gap0} ms')
    print('Scan with the script running')
    t1 = run_scan('script running')
    gap1 = int(value(s, 'GSCRIPTVAR,0,2').split(',')[0])
    runs1 = int(value(s, 'GSCRIPTVAR,0,0').split(',')[0])
    time.sleep(1)
    runs2 = int(value(s, 'GSCRIPTVAR,0,0').split(',')[0])
    print(f'After the scan: longest gap {gap1} ms; runs in the second after the scan {runs2 - runs1}')
    print('  GSCRIPTST,0', value(s, 'GSCRIPTST,0'), '  GSCRIPTERR,0', value(s, 'GSCRIPTERR,0'))

    print('\nResults')
    if t0 is None or t1 is None:
        print('  FAIL: a scan did not run'); ok = False
    else:
        paused = gap1 >= 0.8 * t1 * 1000
        resumed = (runs2 - runs1) >= 50
        same = abs(t1 - t0) <= max(0.1, 0.05 * t0)
        normal = gap0 < 100
        print(f'  {"PASS" if normal else "FAIL"}: script ran normally before the scan (longest gap {gap0} ms)')
        print(f'  {"PASS" if paused else "FAIL"}: script paused during the scan (gap {gap1} ms, scan {t1*1000:.0f} ms)')
        print(f'  {"PASS" if resumed else "FAIL"}: script resumed after the scan ({runs2 - runs1} runs in 1 s)')
        print(f'  {"PASS" if same else "FAIL"}: scan time unchanged ({t0:.3f} s without, {t1:.3f} s with the script)')
        ok = paused and resumed and same and normal
finally:
    try:
        q('STHRDENA,Script0,FALSE')
        q('SCRIPTFREE,0')
        restore()
        print('  Slot 0:', value(s, 'GSCRIPTST,0'), '  RF enable (unchanged):', value(s, f'GRFAENA,{mod}'))
    except Exception as e:
        print('Cleanup failed:', e, '- send SCRIPTFREE,0 and check the scan settings')
print('\nQSCAN pause test', 'PASSED' if ok else 'FAILED')
sys.exit(0 if ok else 1)
