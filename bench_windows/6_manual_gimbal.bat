@echo off
REM Manual gimbal control (75% pitch speed). Click the small pygame window, then hold arrow keys:
REM   UP/DOWN = spin magnet (roll strip), LEFT/RIGHT = yaw (steer). Close the window to stop.
cd /d "%~dp0..\control"
"%~dp0..\vision\.venv\Scripts\python.exe" gimbal_control_logged.py --name manual_position
pause
