"""Magnet turn-rate check without a Hall sensor: spin the magnet UP at each pitch command for a fixed time,
with pauses, while a phone films it (count turns from the video). Logs the exact timing.
Sequence: 5 s still, then for each pct: SPIN 8 s, pause 4 s.  No spin ramp (A999), yaw untouched.
Usage: python spin_for_video.py [pcts=25,35,50,75,100] [spin_s=8] [dir=UP|DOWN]"""
import os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "vision"))
import serial
from platform_io import find_arduino
pcts = [int(p) for p in (sys.argv[1] if len(sys.argv) > 1 else "25,35,50,75,100").split(",")]
spin_s = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
DIR = (sys.argv[3] if len(sys.argv) > 3 else "UP").upper()
KEYS = "0001" if DIR == "DOWN" else "0010"
log = open(os.path.join(HERE, "..", "data", "bench_20261206", "spin_video_timing.csv"), "a")
ser = serial.Serial(find_arduino(), 115200, timeout=0); time.sleep(2.2)
def send(c): ser.write((c + "\n").encode())
def hold(keys, secs):
    t = time.time() + secs
    while time.time() < t:
        send(keys); time.sleep(0.03)
send("A999"); time.sleep(0.05)
t0 = time.time()
log.write(f"# run {time.strftime('%Y-%m-%d %H:%M:%S')}, spin_s {spin_s}, dir {DIR}\npct,start_s,stop_s,wall_start\n")
print("still 5 s"); hold("0000", 5.0)
for p in pcts:
    send(f"S{p:03d}"); time.sleep(0.05)
    a = time.time(); print(f"SPIN {DIR} {p}% for {spin_s} s", flush=True)
    hold(KEYS, spin_s)
    b = time.time(); hold("0000", 4.0)
    log.write(f"{p},{a - t0:.3f},{b - t0:.3f},{a:.3f}\n"); log.flush()
send("S075"); send("0000"); ser.close(); print("SPIN SEQUENCE DONE")
