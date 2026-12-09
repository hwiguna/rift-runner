"""Grab screenshots from the running game over USB serial.

usage: python tools/screenshot.py COM13 out.png [commands-before]
Sends optional command characters first (e.g. "ab" = autoplay + BOOT), then 'S', and
converts the 240x135 big-endian RGB565 frame to a PNG scaled 3x.
"""
import sys, time, serial
from PIL import Image

port, out = sys.argv[1], sys.argv[2]
pre = sys.argv[3] if len(sys.argv) > 3 else ""
wait = float(sys.argv[4]) if len(sys.argv) > 4 else 0.5
s = serial.Serial()
s.port, s.baudrate, s.timeout = port, 115200, 3
s.dtr = s.rts = False   # don't reset the board when opening the port
s.open()
for ch in pre:
    s.write(ch.encode()); time.sleep(0.3)
time.sleep(wait)
s.reset_input_buffer()
s.write(b"S")
buf = b""
deadline = time.time() + 10
while b"FRAME\n" not in buf and time.time() < deadline:
    buf += s.read(64)
buf = buf[buf.index(b"FRAME\n") + 6:]
need = 240 * 135 * 2
while len(buf) < need and time.time() < deadline:
    buf += s.read(need - len(buf))
img = Image.new("RGB", (240, 135))
px = img.load()
for i in range(240 * 135):
    v = (buf[2 * i] << 8) | buf[2 * i + 1]
    px[i % 240, i // 240] = (((v >> 11) & 31) * 255 // 31, ((v >> 5) & 63) * 255 // 63, (v & 31) * 255 // 31)
img.resize((720, 405), Image.NEAREST).save(out)
print("saved", out)
