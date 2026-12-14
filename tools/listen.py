# read the board's log from the USB serial port without resetting it
# usage: listen.py <seconds> [regex]   -> lines prefixed with seconds since start
import os, sys, termios, time, select, re
secs = float(sys.argv[1]); pat = sys.argv[2] if len(sys.argv) > 2 else '.'
fd = os.open('/dev/cu.usbserial-0001', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
t0 = time.time(); buf = b''
while time.time() - t0 < secs:
    r, _, _ = select.select([fd], [], [], 0.2)
    if not r:
        continue
    try:
        buf += os.read(fd, 4096)
    except BlockingIOError:
        continue
    *lines, buf = buf.split(b'\n')
    for raw in lines:
        l = re.sub(r'\x1b\[[0-9;]*m', '', raw.decode('utf-8', 'replace')).strip()
        if re.search(pat, l):
            print('%8.3f %s' % (time.time() - t0, l), flush=True)
os.close(fd)
