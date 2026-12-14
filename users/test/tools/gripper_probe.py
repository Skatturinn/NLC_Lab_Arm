#!/usr/bin/env python3
"""gripper_probe.py : tries each pymycobot gripper command in turn (arm joints do not move). Watch the claw and
note the step number that moves it. 4 s per step."""
import time
from pymycobot import MyCobot280
mc = MyCobot280("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0", 1000000)
time.sleep(0.5)
steps = [
    ("init_gripper()", lambda: mc.init_gripper()),
    ("set_gripper_state(0 = open, 50)", lambda: mc.set_gripper_state(0, 50)),
    ("set_gripper_state(1 = close, 50)", lambda: mc.set_gripper_state(1, 50)),
    ("set_gripper_value(100, 50, type 1 adaptive)", lambda: mc.set_gripper_value(100, 50, 1)),
    ("set_gripper_value(20, 50, type 1 adaptive)", lambda: mc.set_gripper_value(20, 50, 1)),
    ("set_gripper_state(0 = open, 50, type 3 parallel)", lambda: mc.set_gripper_state(0, 50, 3)),
    ("set_gripper_state(1 = close, 50, type 3 parallel)", lambda: mc.set_gripper_state(1, 50, 3)),
    ("set_gripper_value(100, 50, type 4 flexible)", lambda: mc.set_gripper_value(100, 50, 4)),
    ("set_gripper_value(20, 50, type 4 flexible)", lambda: mc.set_gripper_value(20, 50, 4)),
]
for i, (name, f) in enumerate(steps, 1):
    try: r = f()
    except Exception as e: r = "error: %s" % e
    time.sleep(3.0)
    try: v = mc.get_gripper_value()
    except Exception as e: v = "?"
    print("step %d: %-50s reply %s | gripper value now %s" % (i, name, r, v), flush=True)
    time.sleep(1.0)
print("done")
