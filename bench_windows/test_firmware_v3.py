"""Checks firmware v3's speed commands (no motion). Log: firmware_v3_test_log.txt"""
import os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "vision"))
import serial
from platform_io import find_arduino
out = open(os.path.join(HERE, "firmware_v3_test_log.txt"), "w")
ser = serial.Serial(find_arduino(), 115200, timeout=0); time.sleep(2.2); ser.reset_input_buffer()
def ask(c):
    for _ in range(3):
        ser.reset_input_buffer(); ser.write((c + "\n").encode()); t = time.time() + 0.8; b = b""
        while time.time() < t:
            b += ser.read(ser.in_waiting or 1)
            if b.endswith(b"\n") and len(b.strip()) > 0:
                return b.decode().strip()
    return None
for c in ("S050", "P0375", "P0200", "Y020", "Y045", "A020", "S075"):
    line = f"{c} -> {ask(c)}"; print(line); out.write(line + "\n")
ser.write(b"0000\n"); ser.close(); print("V3 TEST DONE"); out.write("V3 TEST DONE\n")
