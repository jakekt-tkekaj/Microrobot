import glob
import pygame
import serial
import time

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", "vision"))
from platform_io import find_arduino
ARDUINO_PORT = find_arduino()   # macOS usbmodem, Windows COMx, or $ARDUINO_PORT
BAUD_RATE = 115200

# Connect to Arduino
arduino = serial.Serial(
    ARDUINO_PORT,
    BAUD_RATE,
    timeout=1
)

# Arduino Uno resets when serial port opens
time.sleep(2)

pygame.init()

screen = pygame.display.set_mode((520, 220))
pygame.display.set_caption("2-DOF Gimbal Controller")

font = pygame.font.SysFont(None, 28)
clock = pygame.time.Clock()

running = True

try:
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

        keys = pygame.key.get_pressed()

        left = keys[pygame.K_LEFT]
        right = keys[pygame.K_RIGHT]
        up = keys[pygame.K_UP]
        down = keys[pygame.K_DOWN]

        # Send the four keyboard states
        command = (
            f"{int(left)}"
            f"{int(right)}"
            f"{int(up)}"
            f"{int(down)}\n"
        )

        arduino.write(command.encode("ascii"))

        # Display controller instructions
        screen.fill((30, 30, 30))

        lines = [
            "2-DOF Gimbal Controller",
            "LEFT / RIGHT: Yaw at 45 deg/s",
            "UP / DOWN: Pitch at calibrated speed",
            "Release keys to stop motion",
            "Close window to exit"
        ]

        for i, line in enumerate(lines):
            text = font.render(
                line, True, (230, 230, 230)
            )
            screen.blit(text, (25, 25 + i * 35))

        pygame.display.flip()

        # Transmit commands 30 times per second
        clock.tick(30)

finally:
    # Stop motion before disconnecting
    if arduino.is_open:
        arduino.write(b"0000\n")
        arduino.flush()
        arduino.close()

    pygame.quit()
