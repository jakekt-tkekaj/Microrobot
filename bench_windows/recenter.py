"""Re-centre the yaw servo: opening the port resets the Uno and the firmware puts yaw at 135 deg (centre)."""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))
import serial
from platform_io import find_arduino
ser = serial.Serial(find_arduino(), 115200, timeout=0); time.sleep(2.5)
t = time.time() + 1.0
while time.time() < t:
    ser.write(b"0000\n"); time.sleep(0.03)
ser.close(); print("yaw re-centred (servo centre, 135 deg)")
