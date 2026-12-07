"""
2-DOF gimbal controller (same controls as gimbal_control.py) that also logs every command to CSV.

Log: ~/Desktop/UHM/Spring 2026/ME 481/ME491_vision/logs/input_<time>.csv, one row per 30 Hz tick:
  wall_time   time.time(), the same clock as the tracker's wall_time column, so the two logs merge
  t           seconds since start
  left,right,up,down   key states sent to the Arduino (1 = pressed)
  yaw_deg     commanded yaw, integrated open loop at YAW_RATE (right = +); 0 = servo centre (firmware
              re-centres the 270-deg yaw servo when the port opens), clamped to +/-135 like the firmware
  pitch_deg   commanded magnet pitch angle, integrated open loop (up = +) at the calibrated rates
              (2026-12-05 Hall calibrations, 2 runs: UP 241-248 deg/s, mean 244 = 0.679 rev/s; DOWN 256-260, mean 258 = 0.717 rev/s)
  pitch_rev   the same in magnet turns
  arduino     any line the Arduino printed back during this tick (empty if the firmware prints nothing)

The integrated angles are commands, not measurements: they ignore acceleration limits and missed
steps. If the firmware can print its step counts, they land in the 'arduino' column and are the better
record of the magnet pose.

Run:  python gimbal_control_logged.py [--name test_label] [--pitch-rate-up 244 --pitch-rate-down 258]
Re-run hall_calibration.py and update the rates if the servo, supply voltage or battery changes.
"""
import argparse
import csv
import glob
import os
import time

import pygame
import serial

YAW_RATE = 45.0          # deg/s, from the controller's own description

ap = argparse.ArgumentParser()
ap.add_argument("--pitch-rate-up", type=float, default=244.0, help="UP pitch speed, deg/s (mean of 2 Hall calibrations)")
ap.add_argument("--pitch-rate-down", type=float, default=258.0, help="DOWN pitch speed, deg/s (mean of 2 Hall calibrations)")
ap.add_argument("--name", default="", help="test label added to the log file name, e.g. T1_up_d40_r1")
ap.add_argument("--pitch-speed", type=int, default=75,
                help="pitch speed, %% of full; needs gimbal_firmware_v2 unless 75. The rev/s defaults above are for 75 %%: "
                     "at other speeds re-run hall_calibration.py and pass --pitch-rate-up/--pitch-rate-down")
_owen = os.path.expanduser("~/Desktop/UHM/Spring 2026/ME 481/ME491_vision/logs")
_repo = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision", "logs")
ap.add_argument("--logdir", default=_owen if os.path.isdir(_owen) else _repo)
args = ap.parse_args()

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", "vision"))
from platform_io import find_arduino
ARDUINO_PORT = find_arduino()   # macOS usbmodem, Windows COMx, or $ARDUINO_PORT
arduino = serial.Serial(ARDUINO_PORT, 115200, timeout=0)
time.sleep(2)            # Uno resets when the port opens
arduino.reset_input_buffer()
arduino.write(f"S{args.pitch_speed:03d}\n".encode("ascii"))     # v2 firmware replies "SPEED x.xx"; v1 ignores it
time.sleep(0.3)
_reply = arduino.read(arduino.in_waiting or 0).decode("ascii", "replace").strip()
print(f"pitch speed {args.pitch_speed}%: board says {_reply or 'nothing (v1 firmware: speed stays 75%)'}")

os.makedirs(args.logdir, exist_ok=True)
tag = (f"_s{args.pitch_speed:03d}" if args.pitch_speed != 75 else "") + \
      (("_" + "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.name)) if args.name else "")
log_path = os.path.join(args.logdir, time.strftime("input_%Y%m%d_%H%M%S") + tag + ".csv")
log_f = open(log_path, "w", newline="")
log = csv.writer(log_f)
log.writerow(["wall_time", "t", "left", "right", "up", "down", "yaw_deg", "pitch_deg", "pitch_rev", "arduino"])
print(f"Logging to {log_path}")

pygame.init()
screen = pygame.display.set_mode((520, 260))
pygame.display.set_caption("2-DOF Gimbal Controller (logging)")
font = pygame.font.SysFont(None, 28)
clock = pygame.time.Clock()

t0 = time.time()
t_prev = t0
yaw = pitch = 0.0
rx = b""
running = True

try:
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

        keys = pygame.key.get_pressed()
        left, right = int(keys[pygame.K_LEFT]), int(keys[pygame.K_RIGHT])
        up, down = int(keys[pygame.K_UP]), int(keys[pygame.K_DOWN])
        arduino.write(f"{left}{right}{up}{down}\n".encode("ascii"))

        now = time.time()
        dt = now - t_prev
        t_prev = now
        yaw = min(max(yaw + YAW_RATE * (right - left) * dt, -135.0), 135.0)   # 270-deg servo, starts centred
        pitch += (args.pitch_rate_up * up - args.pitch_rate_down * down) * dt

        rx += arduino.read(arduino.in_waiting or 0)
        lines = rx.split(b"\n")
        rx = lines.pop()
        back = " | ".join(l.decode("ascii", "replace").strip() for l in lines if l.strip())

        log.writerow([f"{now:.4f}", f"{now - t0:.4f}", left, right, up, down, f"{yaw:.2f}",
                      f"{pitch:.2f}", f"{pitch / 360:.4f}", back])

        screen.fill((30, 30, 30))
        txt = ["2-DOF Gimbal Controller  (REC)",
               "LEFT / RIGHT: Yaw at 45 deg/s",
               "UP / DOWN: Pitch 0.68 / 0.72 rev/s",
               f"yaw {yaw:7.1f} deg   pitch {pitch / 360:6.2f} rev",
               f"t {now - t0:6.1f} s   close window to stop",
               os.path.basename(log_path)]
        for i, line in enumerate(txt):
            screen.blit(font.render(line, True, (230, 230, 230)), (25, 20 + i * 36))
        pygame.display.flip()
        clock.tick(30)
finally:
    if arduino.is_open:
        arduino.write(b"0000\n")
        arduino.flush()
        arduino.close()
    log_f.close()
    print(f"Saved {log_path}")
    pygame.quit()
