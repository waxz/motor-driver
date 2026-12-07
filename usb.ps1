param(
    [string]$Distro = ""   # WSL distro name; empty = default distro
)

Write-Host "====================================================" -ForegroundColor Cyan
Write-Host "    INTERACTIVE WINDOWS TO WSL USB BIND MANAGER"
Write-Host "====================================================" -ForegroundColor Cyan

if (-not (Get-Command usbipd -ErrorAction SilentlyContinue)) {
    Write-Error "usbipd not found. Install it with: winget install usbipd"
    exit 1
}

# 1. Fetch connected devices (lines that start with a BUSID such as 2-3).
#    Stop at the 'Persisted' section so stale entries are not listed.
$devices = @()
foreach ($line in (usbipd list)) {
    if ($line -match '^Persisted') { break }
    if ($line -match '^\d+-\d+\s') { $devices += $line.TrimEnd() }
}

if ($devices.Count -eq 0) {
    Write-Error "No USB devices detected or usbipd service is down."
    exit 1
}

# 2. Interactive selection menu
Write-Host "`nSelect the target USB device to attach to WSL:"
Write-Host "----------------------------------------------------"
for ($i = 0; $i -lt $devices.Count; $i++) {
    Write-Host ("  [{0}] {1}" -f ($i + 1), $devices[$i])
}
Write-Host "----------------------------------------------------"

$choice = 0
while ($choice -lt 1 -or $choice -gt $devices.Count) {
    $inputVal = Read-Host "Enter choice (1-$($devices.Count))"
    if ($inputVal -match '^[0-9]+$') {
        $choice = [int]$inputVal
    }
}

# 3. Parse BUSID
$selectedDevice = $devices[$choice - 1]
$busId = ($selectedDevice.Trim() -split '\s+')[0]
Write-Host "`nSelected BUSID: [$busId]" -ForegroundColor Green

# 4. Bind (once, needs admin) and attach
$distroArg = if ($Distro) { "--distribution $Distro" } else { "" }

if ($selectedDevice -match "Attached") {
    Write-Host "Device is already attached to a WSL instance." -ForegroundColor Yellow
} else {
    if ($selectedDevice -match "Not shared") {
        Write-Host "Binding device... (accept the admin UAC prompt)"
        Start-Process usbipd -ArgumentList "bind --busid $busId" -Verb RunAs -Wait
    }
    Write-Host "Attaching USB device to WSL..."
    # attach does not need admin once the device is bound
    usbipd attach --wsl $Distro --busid $busId 2>&1 | Out-Host
    if ($LASTEXITCODE -ne 0) {
        Write-Host "Attach failed (see message above)." -ForegroundColor Red
        exit 1
    }
}

# Done. Inside WSL run: lsusb ; ls /dev/ttyACM*
Write-Host "`nDone. In WSL run: lsusb ; ls /dev/ttyACM*" -ForegroundColor Green
Write-Host "===================================================="
