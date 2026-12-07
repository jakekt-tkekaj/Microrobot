# Flash control\arduino\gimbal_firmware_v2 to the Uno using the arduino-cli bundled with Arduino IDE 2.
# Close Arduino IDE's Serial Monitor and any gimbal/vision script first (they hold the port). Log: flash_log.txt
$root = Split-Path -Parent $PSScriptRoot
$log = "$PSScriptRoot\flash_log.txt"
"flash started $(Get-Date)" | Out-File $log -Encoding utf8
function L($m) { Write-Host $m; $m | Out-File $log -Append -Encoding utf8 }
$cands = @("$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe",
           "$env:ProgramFiles\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe")
$cli = $cands | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $cli) { $cli = (Get-ChildItem "$env:LOCALAPPDATA\Programs\Arduino IDE" -Recurse -Filter arduino-cli.exe -ErrorAction SilentlyContinue | Select-Object -First 1).FullName }
if (-not $cli) { L "FLASH FAILED: arduino-cli.exe not found"; Read-Host "Enter to close"; exit 1 }
L "cli: $cli"
$port = if ($env:ARDUINO_PORT) { $env:ARDUINO_PORT } else { "COM3" }
$sketch = "$root\control\arduino\gimbal_firmware_v2"
L "== board list =="; (& $cli board list 2>&1 | Out-String) | ForEach-Object { L $_ }
L "== core install arduino:avr (no-op if present) =="; (& $cli core install arduino:avr 2>&1 | Out-String) | ForEach-Object { L $_ }
L "== lib install Servo =="; (& $cli lib install Servo 2>&1 | Out-String) | ForEach-Object { L $_ }
L "== compile =="; (& $cli compile --fqbn arduino:avr:uno $sketch 2>&1 | Out-String) | ForEach-Object { L $_ }
if ($LASTEXITCODE -ne 0) { L "FLASH FAILED at compile"; Read-Host "Enter to close"; exit 1 }
L "== upload to $port =="; (& $cli upload -p $port --fqbn arduino:avr:uno $sketch 2>&1 | Out-String) | ForEach-Object { L $_ }
if ($LASTEXITCODE -ne 0) { L "FLASH FAILED at upload (port busy? close Serial Monitor / other scripts)"; Read-Host "Enter to close"; exit 1 }
L "FLASH OK"
Read-Host "Press Enter to close"
