"""Bench runner: runs Python scripts from THIS repo that Claude queues, one at a time.

Claude writes a job file queue/<id>.json = {"script": "vision/auto_roll.py", "args": ["--pitch-speed", "50"]}.
Only .py files inside the Microrobot repo (outside .venv) are allowed, always run with the vision venv's
Python. No other commands. Output -> runs/<id>.log, exit code -> runs/<id>.done.
Stop it any time by closing this window (or Ctrl+C). STOP file in queue/ also stops it.
"""
import json, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
PY = os.path.join(REPO, "vision", ".venv", "Scripts", "python.exe")
Q, RUNS = os.path.join(HERE, "queue"), os.path.join(HERE, "runs")
os.makedirs(Q, exist_ok=True); os.makedirs(RUNS, exist_ok=True)
print(f"Bench runner ready. Watching {Q}\nClose this window to stop.\n")
with open(os.path.join(RUNS, "runner_status.txt"), "w") as f: f.write(f"running since {time.ctime()}\n")
while True:
    if os.path.exists(os.path.join(Q, "STOP")):
        os.remove(os.path.join(Q, "STOP")); print("STOP received"); break
    jobs = sorted(f for f in os.listdir(Q) if f.endswith(".json"))
    if not jobs: time.sleep(1); continue
    jf = os.path.join(Q, jobs[0]); jid = jobs[0][:-5]
    try:
        job = json.load(open(jf)); os.remove(jf)
        script = os.path.abspath(os.path.join(REPO, job["script"]))
        args = [str(a) for a in job.get("args", [])]
        if not (script.startswith(REPO + os.sep) and script.endswith(".py") and os.path.isfile(script)
                and ".venv" not in script):
            raise ValueError(f"refused: {job['script']}")
    except Exception as e:
        open(os.path.join(RUNS, jid + ".done"), "w").write(f"error {e}\n"); print("job", jid, e); continue
    print(f"[{time.strftime('%H:%M:%S')}] {jid}: {job['script']} {' '.join(args)}")
    with open(os.path.join(RUNS, jid + ".log"), "w", buffering=1) as log:
        p = subprocess.Popen([PY, "-u", script] + args, cwd=os.path.dirname(script),
                             stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        rc = p.wait()
    open(os.path.join(RUNS, jid + ".done"), "w").write(f"exit {rc}\n")
    print(f"   -> exit {rc}")
