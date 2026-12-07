@echo off
cd /d "%~dp0..\vision"
"%~dp0..\vision\.venv\Scripts\python.exe" "%~dp0test_firmware.py"
pause
