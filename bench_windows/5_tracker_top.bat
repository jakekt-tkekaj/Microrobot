@echo off
REM Live top-view tracker. Keys: H help, C calibrate, O origin, click = lock strip, Q quit
cd /d "%~dp0..\vision"
".venv\Scripts\python.exe" strip_tracker.py --cam 0 --mode top
pause
