"""Cross-platform camera and Arduino helpers (macOS, Windows, Linux).

The scripts were first written on a Mac (AVFoundation camera backend, /dev/cu.usbmodem* ports).
These helpers pick the right backend/port for whatever machine runs them.
Override the port with the ARDUINO_PORT environment variable (e.g. set ARDUINO_PORT=COM5).
"""
import glob
import os
import sys


def find_arduino():
    env = os.environ.get("ARDUINO_PORT")
    if env:
        return env
    if sys.platform == "darwin":
        ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    else:
        from serial.tools import list_ports
        found = list(list_ports.comports())
        def looks_arduino(p):
            desc = f"{p.description or ''} {p.manufacturer or ''}".lower()
            return p.vid in (0x2341, 0x2A03, 0x1A86, 0x0403, 0x10C4) or "arduino" in desc or "ch340" in desc
        ports = [p.device for p in found if looks_arduino(p)] or [p.device for p in found]
    if not ports:
        raise SystemExit("No Arduino serial port found - is it plugged in? (or set ARDUINO_PORT, e.g. COM5)")
    print(f"Using Arduino on {ports[0]}")
    return ports[0]


def cam_backend():
    import cv2
    if sys.platform == "darwin":
        return cv2.CAP_AVFOUNDATION
    if sys.platform.startswith("win"):
        return cv2.CAP_DSHOW          # DirectShow: fast open, honours width/height
    return cv2.CAP_ANY


def open_camera(index):
    import cv2
    cap = cv2.VideoCapture(index, cam_backend())
    if not cap.isOpened() and sys.platform.startswith("win"):
        cap = cv2.VideoCapture(index, cv2.CAP_MSMF)
    return cap


def boost_priority():
    """Give this process High CPU priority on Windows (smooth camera + serial control loop)."""
    if sys.platform.startswith("win"):
        try:
            import ctypes
            k = ctypes.windll.kernel32
            k.SetPriorityClass(k.GetCurrentProcess(), 0x00000080)   # HIGH_PRIORITY_CLASS
        except Exception as e:
            print("priority boost failed:", e)
