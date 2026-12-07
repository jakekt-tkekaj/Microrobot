"""Record the rig camera while spinning the magnet at each pitch command (same sequence as spin_for_video.py),
for counting magnet turns from a marked cube face. Saves vision/logs/spin_<stamp>.mp4 + _frames.csv (frame times)
+ _timing.csv (spin windows). Usage: python record_spin.py [pcts=25,35,50,75,100] [spin_s=8] [cam=0]"""
import csv, os, sys, threading, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "vision"))
import cv2, serial
from platform_io import find_arduino, open_camera, boost_priority
boost_priority()
pcts = [int(p) for p in (sys.argv[1] if len(sys.argv) > 1 else "25,35,50,75,100").split(",")]
spin_s = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
cam = int(sys.argv[3]) if len(sys.argv) > 3 else 0
stamp = time.strftime("%Y%m%d_%H%M%S"); base = os.path.join(HERE, "..", "vision", "logs", f"spin_{stamp}")
cap = open_camera(cam); cap.set(3, 640); cap.set(4, 480)          # 640x480 = ~30 fps on this camera
ok, img = cap.read()
vw = cv2.VideoWriter(base + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"), 30, (img.shape[1], img.shape[0]))
fcsv = csv.writer(open(base + "_frames.csv", "w", newline="")); fcsv.writerow(["frame", "wall_time"])
done = [False]
def grab():
    n = 0
    while not done[0]:
        ok, im = cap.read()
        if ok:
            vw.write(im); fcsv.writerow([n, f"{time.time():.4f}"]); n += 1
th = threading.Thread(target=grab, daemon=True); th.start()
ser = serial.Serial(find_arduino(), 115200, timeout=0); time.sleep(2.2)
def send(c): ser.write((c + "\n").encode())
def hold(keys, secs):
    t = time.time() + secs
    while time.time() < t:
        send(keys); time.sleep(0.03)
send("A999"); time.sleep(0.05)
tcsv = csv.writer(open(base + "_timing.csv", "w", newline="")); tcsv.writerow(["pct", "wall_start", "wall_stop"])
hold("0000", 3.0)
for p in pcts:
    send(f"S{p:03d}"); time.sleep(0.05)
    a = time.time(); print(f"SPIN {p}%", flush=True); hold("0010", spin_s); b = time.time()
    tcsv.writerow([p, f"{a:.4f}", f"{b:.4f}"]); hold("0000", 3.0)
send("S075"); send("0000"); ser.close()
done[0] = True; th.join(1.0); vw.release(); cap.release()
print("saved", base + ".mp4")
