#!/usr/bin/env python3
"""base_cal_monitor.py : live BASE IMU accelerometer calibration while the base is tilted by hand.
Prints the base's tilt and calibration twice a second; when its accelerometer has been at level 3 for 1 s,
sends CALSAVE to the ESP32 (saves every IMU's level-3 parts; the ESP32 restores them at boot) and exits.
ESP32 port only (never the arm port). Does not reset the ESP32. Gives up after 5 minutes."""
import serial, struct, time, math
P = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
s = serial.Serial(P, 500000, timeout=0.05)
buf = b''; t0 = time.time(); last_print = 0; at3_since = None; up0 = None
while time.time() - t0 < 300:
    buf += s.read(4096)
    pk = None
    while True:
        i = buf.find(b'\xaa\xbb')
        if i < 0 or len(buf) < i + 235: break
        c = 0
        for b in buf[i+2:i+234]: c ^= b
        if c == buf[i+234]: pk = buf[i:i+235]; buf = buf[i+235:]
        else: buf = buf[i+2:]
    if pk is None: continue
    o = 6 + 2 * 57                                   # slot 2 = BASE
    w, x, y, z = struct.unpack_from('<4d', pk, o); cal = pk[o + 56]
    up = (2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y))   # world up in the chip frame
    if up0 is None: up0 = up
    tilt = math.degrees(math.acos(max(-1, min(1, sum(a*b for a, b in zip(up, up0))))))
    acc = (cal >> 2) & 3
    now = time.time()
    if now - last_print > 0.5:
        last_print = now
        print(f"t {now-t0:5.1f} s   base tilt {tilt:5.1f} deg   BASE calibration gyro {(cal>>4)&3}  ACCEL {acc}", flush=True)
    at3_since = (at3_since or now) if acc == 3 else None
    if at3_since and now - at3_since > 1.0:
        print("BASE accelerometer at 3 - hold still, saving...", flush=True)
        s.write(b'CALSAVE\n'); end = time.time() + 3; out = b''
        while time.time() < end: out += s.read(4096)
        for line in out.split(b'\n'):
            k = line.find(b'MSG,')
            if k >= 0: print(line[k:].decode(errors='replace').strip())
        print("DONE. Put the base back exactly where it was (flat, same place).")
        break
else:
    print("gave up after 5 minutes: BASE accelerometer did not reach 3 (nothing saved)")
s.close()
