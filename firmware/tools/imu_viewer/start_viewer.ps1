param(
    [string]$Port = "",
    [switch]$Mock,
    [int]$HttpPort = 8765,
    [switch]$NoBrowser
)
# One-click starter for the V3 Digital Twin viewer (Windows).
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path

# 1) Find Python 3 (PlatformIO's bundled one first, then system Python)
$candidates = @(
    "$env:USERPROFILE\.platformio\penv\Scripts\python.exe",
    "py", "python"
)
$py = $null
foreach ($c in $candidates) {
    try {
        & $c -c "import sys; assert sys.version_info >= (3,9)" 2>$null
        if ($LASTEXITCODE -eq 0) { $py = $c; break }
    } catch { }
}
if (-not $py) { Write-Host "Python 3.9+ nicht gefunden. Installiere es von python.org (Haken bei 'Add to PATH')." -ForegroundColor Red; exit 1 }

# 2) Make sure pyserial is available
& $py -c "import serial" 2>$null
if ($LASTEXITCODE -ne 0) {
    Write-Host "Installiere pyserial ..."
    & $py -m pip install --user pyserial
}

# 3) Pick the serial port automatically if a single ESP/USB port is present
$args2 = @("$here\server.py", "--http-port", $HttpPort)
if ($Mock) {
    $args2 += "--mock"
} else {
    if (-not $Port) {
        $detected = & $py -c "import serial.tools.list_ports as p; ps = list(p.comports()); esp = [x for x in ps if x.vid == 0x303A]; usb = [x for x in ps if x.vid is not None]; print(esp[0].device if len(esp) == 1 else (usb[0].device if len(usb) == 1 else ''))"
        if ($detected) {
            $Port = $detected.Trim()
            Write-Host "Board automatisch erkannt: $Port" -ForegroundColor Cyan
        } else {
            Write-Host "Verfuegbare COM-Ports:"
            & $py -c "import serial.tools.list_ports as p; [print(' ', x.device, '-', x.description) for x in p.comports()]"
            while (-not $Port) {
                $Port = (Read-Host "COM-Port eingeben (z.B. COM10 oder 10)").Trim()
            }
        }
    }
    $Port = $Port.Trim()
    if ($Port -match '^\d+$') { $Port = "COM$Port" }
    elseif ($Port -match '^com(\d+)$') { $Port = "COM$($Matches[1])" }
    $args2 += @("--port", $Port)
}

# 4) Open the browser shortly after the server is up, then run the server (Ctrl+C to stop)
if (-not $NoBrowser) {
    Start-Job -ScriptBlock { param($u) Start-Sleep 2; Start-Process $u } -ArgumentList "http://127.0.0.1:$HttpPort/" | Out-Null
}
Write-Host "Viewer laeuft auf http://127.0.0.1:$HttpPort/  (Beenden: Ctrl+C)" -ForegroundColor Green
& $py @args2
