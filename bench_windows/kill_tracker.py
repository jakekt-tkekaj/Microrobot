"""End stray strip_tracker.py processes (they hold the camera). Never touches the bench runner."""
import json, os, subprocess
ps = ("Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*strip_tracker.py*' } | "
      "Select-Object ProcessId, CommandLine | ConvertTo-Json")
r = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True)
items = json.loads(r.stdout) if r.stdout.strip() else []
items = [items] if isinstance(items, dict) else items
me = os.getpid()
for it in items:
    pid, cmd = it["ProcessId"], it["CommandLine"] or ""
    if pid == me or "runner.py" in cmd or "kill_tracker" in cmd:
        continue
    k = subprocess.run(["taskkill", "/PID", str(pid), "/T", "/F"], capture_output=True, text=True)
    print("ended", pid, cmd[-80:], "|", k.stdout.strip() or k.stderr.strip())
print("found", len(items), "strip_tracker process(es)")
