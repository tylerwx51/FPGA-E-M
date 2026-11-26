"""Run U-Boot commands over the DE10-Nano UART: uboot_cmd.py 'cmd1' 'cmd2' ..."""
import os, sys, time, termios
fd = os.open("/dev/ttyUSB0", os.O_RDWR | os.O_NOCTTY)
a = termios.tcgetattr(fd)
a[0] = termios.IGNPAR; a[1] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL; a[3] = 0
a[4] = a[5] = termios.B115200; a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 1
termios.tcsetattr(fd, termios.TCSANOW, a); termios.tcflush(fd, termios.TCIOFLUSH)
def until_prompt(t):
    end, out = time.time() + t, b""
    while time.time() < end and not out.endswith(b"=> "): out += os.read(fd, 4096)
    return out.decode(errors="replace")
os.write(fd, b"\x03"); termios.tcdrain(fd); until_prompt(2)
for c in sys.argv[1:]:
    os.write(fd, c.encode() + b"\r"); termios.tcdrain(fd)
    print(until_prompt(60).replace("\r", ""), end="")
print()
