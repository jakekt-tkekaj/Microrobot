"""Save one raw camera frame to vision/logs/frame_<name>.jpg (args: name [cam])"""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))
import cv2
from platform_io import open_camera
name = sys.argv[1] if len(sys.argv) > 1 else "grab"; cam = int(sys.argv[2]) if len(sys.argv) > 2 else 0
cap = open_camera(cam); cap.set(3, 1280); cap.set(4, 720)
for _ in range(20): ok, img = cap.read()
f = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision", "logs", f"frame_{name}.jpg")
cv2.imwrite(f, img); print("saved", f, img.shape)
