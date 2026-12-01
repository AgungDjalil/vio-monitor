# VIO Monitor on Windows 10/11 - one-time setup.  Run in PowerShell:
#   powershell -ExecutionPolicy Bypass -File install_windows.ps1
# Installs Python 3 and cloudflared (winget), the Python packages, makes the SSH key this
# PC uses to reach the relay server, and asks for that server's user@host (relay_host.txt).  The OpenSSH client is part of Windows 10/11.
$ErrorActionPreference = "Stop"
function Have($c) { [bool](Get-Command $c -ErrorAction SilentlyContinue) }

if (-not (Have ssh)) {
  Write-Host "Installing the Windows OpenSSH client (needs admin) ..."
  Add-WindowsCapability -Online -Name OpenSSH.Client~~~~0.0.1.0 | Out-Null
}
if (-not (Have python)) { winget install -e --id Python.Python.3.12 --accept-source-agreements --accept-package-agreements }
if (-not (Have cloudflared)) { winget install -e --id Cloudflare.cloudflared --accept-source-agreements --accept-package-agreements }
$env:Path = [Environment]::GetEnvironmentVariable("Path", "Machine") + ";" + [Environment]::GetEnvironmentVariable("Path", "User")

python -m pip install --upgrade --quiet pip
python -m pip install --quiet PyQt5 matplotlib numpy

$key = Join-Path $HOME ".ssh\vio_relay_ed25519"
if (-not (Test-Path $key)) {
  New-Item -ItemType Directory -Force (Join-Path $HOME ".ssh") | Out-Null
  ssh-keygen -q -t ed25519 -N '""' -C "vio-monitor@$env:COMPUTERNAME" -f $key
}
$hostFile = Join-Path (Split-Path $PSScriptRoot -Parent) "relay_host.txt"
if (-not (Test-Path $hostFile)) {
  $h = Read-Host "Relay server SSH (user@host, ask the administrator)"
  Set-Content -Path $hostFile -Value $h.Trim() -Encoding ascii
}
Write-Host ""
Write-Host "Done.  Send this ONE line to whoever administers home-server (it only allows the VIO relay port):"
Write-Host ""
Get-Content "$key.pub"
Write-Host ""
Write-Host "Then start the monitor with 'VIO Monitor.bat' (drone2 by default)."
