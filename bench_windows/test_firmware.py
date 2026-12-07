"""Checks firmware v2 answers the pitch-speed command (no motion). Log: firmware_test_log.txt"""
import os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "vision"))
out = open(os.path.join(HERE, "firmware_test_log.txt"), "w")
def log(*a):
    s = " ".join(map(str, a)); print(s); out.write(s + "\n"); out.flush()
import serial
from platform_io import find_arduino
from auto_roll import set_pitch_speed
port = find_arduino(); log("port", port)
ser = serial.Serial(port, 115200, timeout=0); time.sleep(2.0); ser.reset_input_buffer()
for pct in (50, 100, 75):
    log(f"S{pct:03d} ->", set_pitch_speed(ser, pct))
ser.write(b"0000\n"); ser.close(); log("FIRMWARE TEST DONE")
