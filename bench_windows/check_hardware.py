"""Lists serial ports and saves one frame per camera index to bench_windows/camera_probe/. Log: check_log.txt"""
import os, sys, time, traceback
HERE = os.path.dirname(os.path.abspath(__file__))
out = open(os.path.join(HERE, "check_log.txt"), "w")
def log(*a):
    s = " ".join(str(x) for x in a); print(s); out.write(s + "\n"); out.flush()
try:
    import cv2, numpy, serial
    from serial.tools import list_ports
    log("python", sys.version.split()[0], "cv2", cv2.__version__, "numpy", numpy.__version__, "pyserial", serial.__version__)
    for p in list_ports.comports():
        log("SERIAL", p.device, "|", p.description, "| vid", hex(p.vid) if p.vid else None, "| mfr", p.manufacturer)
    sys.path.insert(0, os.path.join(HERE, "..", "vision"))
    from platform_io import find_arduino
    try: log("find_arduino ->", find_arduino())
    except SystemExit as e: log("find_arduino ->", e)
    d = os.path.join(HERE, "camera_probe"); os.makedirs(d, exist_ok=True)
    for i in range(4):
        cap = cv2.VideoCapture(i, cv2.CAP_DSHOW)
        if not cap.isOpened(): log("CAMERA", i, "not opened"); continue
        cap.set(3, 1280); cap.set(4, 720)
        ok = False
        for _ in range(20): ok, img = cap.read()
        if ok:
            f = os.path.join(d, f"cam{i}.jpg"); cv2.imwrite(f, img)
            log("CAMERA", i, "OK", img.shape[1], "x", img.shape[0], "->", f)
        else: log("CAMERA", i, "opened but no frame")
        cap.release()
except Exception:
    log(traceback.format_exc())
log("CHECK DONE")
