# One-time setup for the ME491 bench PC (Windows). Log: bench_windows\setup_log.txt
$ErrorActionPreference = "Continue"
$root = Split-Path -Parent $PSScriptRoot
Start-Transcript -Path "$PSScriptRoot\setup_log.txt" -Force | Out-Null

function Find-Python {
    foreach ($c in @("$env:LOCALAPPDATA\Programs\Python\Python313\python.exe",
                     "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe",
                     "C:\Program Files\Python313\python.exe")) { if (Test-Path $c) { return $c } }
    $py = Get-Command py -ErrorAction SilentlyContinue
    if ($py) { return (& py -3 -c "import sys;print(sys.executable)") }
    return $null
}

Write-Host "== 1. Python =="
$python = Find-Python
if (-not $python) {
    Write-Host "Installing Python 3.13 with winget (accept any prompts)..."
    winget install -e --id Python.Python.3.13 --scope user --accept-package-agreements --accept-source-agreements
    $python = Find-Python
}
if (-not $python) { Write-Host "SETUP FAILED: Python not found after install."; Stop-Transcript; exit 1 }
Write-Host "Python: $python"; & $python --version

Write-Host "== 2. vision venv =="
$venv = "$root\vision\.venv"
if (-not (Test-Path "$venv\Scripts\python.exe")) { & $python -m venv $venv }
$vpy = "$venv\Scripts\python.exe"
& $vpy -m pip install --upgrade pip
& $vpy -m pip install -r "$root\vision\requirements.txt" pyserial matplotlib pygame
if ($LASTEXITCODE -ne 0) {
    Write-Host "Pinned versions failed; installing unpinned..."
    & $vpy -m pip install numpy opencv-contrib-python pyserial matplotlib pygame
}

Write-Host "== 3. checks =="
& $vpy -c "import cv2, numpy, serial, pygame, matplotlib; print('cv2', cv2.__version__, 'numpy', numpy.__version__)"
& $vpy -c "from serial.tools import list_ports; ps=list(list_ports.comports()); print('SERIAL PORTS:', [(p.device, p.description) for p in ps])"
Push-Location "$root\vision"
& $vpy -c "import cv2; [print('CAMERA', i, 'opened' if cv2.VideoCapture(i, cv2.CAP_DSHOW).read()[0] else 'none') for i in range(4)]"
Pop-Location
Write-Host "SETUP DONE"
Stop-Transcript | Out-Null
Read-Host "Press Enter to close"
