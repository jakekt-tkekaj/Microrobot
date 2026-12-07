"""Grab one camera frame, run the tracker, save logs/snap.jpg and print the strip position."""
import cv2, time, strip_tracker as st
from platform_io import open_camera
cap = open_camera(0); cap.set(3, 1280); cap.set(4, 720)
for _ in range(15): ok, img = cap.read()
view = st.load_settings()["top"]; tr = st.Tracker(25)
for _ in range(6): r = tr.measure(img, view, "top"); ok, img = cap.read()
r = tr.measure(img, view, "top")
print("robot", None if r["robot"] is None else r["robot"]["w"], "magnet", None if r["magnet"] is None else r["magnet"]["w"])
cv2.imwrite(str(st.LOGDIR / "snap.jpg"), img); cap.release()
