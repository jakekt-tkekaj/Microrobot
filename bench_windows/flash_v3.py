"""Compile + upload control/arduino/gimbal_firmware_v3 to the Uno with Arduino IDE's bundled arduino-cli."""
import glob, os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "vision"))
from platform_io import find_arduino
sketch = os.path.join(HERE, "..", "control", "arduino", "gimbal_firmware_v3")
la = os.environ.get("LOCALAPPDATA", "")
c = glob.glob(os.path.join(la, "Programs", "Arduino IDE", "**", "arduino-cli.exe"), recursive=True)
if not c: sys.exit("arduino-cli.exe not found")
cli, port = c[0], find_arduino()
for args in (["compile", "--fqbn", "arduino:avr:uno", sketch], ["upload", "-p", port, "--fqbn", "arduino:avr:uno", sketch]):
    print(">", " ".join(args), flush=True)
    r = subprocess.run([cli] + args, capture_output=True, text=True)
    print(r.stdout[-1500:], r.stderr[-1500:], flush=True)
    if r.returncode: sys.exit(f"FAILED: {args[0]}")
print("FLASH V3 OK")
