# Serial helpers for the MIPS scripting hardware tests (pyserial).
#
# Closing the port drops DTR and MIPS resets its USB port, so the port can be missing for a
# moment after another program (gsc.py) used it: open_port retries for about 20 seconds.
import re, time, serial

def open_port(port):
    for _ in range(40):
        try:
            s = serial.Serial(port, 115200, timeout=0.05)
            time.sleep(0.3)
            s.reset_input_buffer()
            return s
        except Exception:
            time.sleep(0.5)
    raise SystemExit('could not open ' + port)

def clean(b):
    # On a bare Due the front panel button pin floats and, with the display off, its interrupt
    # prints these lines at random. Not seen on a MIPS.
    return b.replace(b'Button pressed.\r\n', b'').replace(b'Button rotated.\r\n', b'')

def show(b):
    # Reply bytes as one readable line: <ACK>, <NAK>, lines joined with |
    b = clean(b)
    return (b.decode(errors='replace').replace('\x06', '<ACK>').replace('\x15', '<NAK>')
            .replace('\r', '').strip().replace('\n', ' | '))

def xfer(s, c, wait=0.4):
    # Sends one command and collects everything that arrives for wait seconds
    s.write((c + '\n').encode())
    t = time.time()
    out = b''
    while time.time() - t < wait:
        out += s.read(s.in_waiting or 1)
    return out

def value(s, c, wait=0.4):
    # Sends a get command and returns the text after the ACK (first line), or None on a NAK
    r = show(xfer(s, c, wait))
    m = re.search(r'<ACK>([^|]*)', r)
    if not m:
        return None
    v = m.group(1).strip()
    return v

def wait_reply(s, c, timeout):
    # Sends a command and waits until its reply line arrives; returns (seconds, reply text).
    # Used to time a blocking command: a command sent behind it is answered when it finishes.
    s.write((c + '\n').encode())
    t = time.time()
    out = b''
    while time.time() - t < timeout:
        out += s.read(s.in_waiting or 1)
        txt = show(out)
        if ('<ACK>' in txt or '<NAK>' in txt) and out.endswith(b'\n'):
            return time.time() - t, txt
    return None, show(out)
