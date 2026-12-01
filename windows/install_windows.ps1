# VIO Monitor on Windows 10/11 - one-time setup.  Run in PowerShell in the repository folder:
#   powershell -ExecutionPolicy Bypass -File windows\install_windows.ps1
# Installs Python 3 (winget) and the Python packages, and allows the monitor's UDP
# telemetry through the Windows Firewall on Private networks (asks for admin once).
$ErrorActionPreference = "Stop"
function Have($c) { [bool](Get-Command $c -ErrorAction SilentlyContinue) }

if (-not (Have python)) {
  winget install -e --id Python.Python.3.12 --accept-source-agreements --accept-package-agreements
  $env:Path = [Environment]::GetEnvironmentVariable("Path", "Machine") + ";" + [Environment]::GetEnvironmentVariable("Path", "User")
}
python -m pip install --upgrade --quiet pip
python -m pip install --quiet PyQt5 matplotlib numpy

# The drone answers the monitor's HELLO from UDP 9100 to a random local port: allow python
# to receive UDP on Private networks (the WiFi must be set to "Private" in Windows settings).
$py = (python -c "import sys; print(sys.executable)").Trim()
$rule = "VIO Monitor (UDP in)"
$fwCmd = "-NoProfile -Command `"Remove-NetFirewallRule -DisplayName '$rule' -ErrorAction SilentlyContinue; " +
        "New-NetFirewallRule -DisplayName '$rule' -Direction Inbound -Program '$py' -Protocol UDP -Action Allow -Profile Private | Out-Null`""
Start-Process powershell -Verb RunAs -Wait -ArgumentList $fwCmd
Write-Host "Firewall rule '$rule' for $py"

# Optional: the Start/Stop/Restart/Log buttons run "ssh truf@<drone> sudo systemctl ..." and
# need a key the drones accept.  The OpenSSH client is part of Windows 10/11.
$key = Join-Path $HOME ".ssh\id_ed25519"
if ((Have ssh-keygen) -and -not (Test-Path $key)) {
  New-Item -ItemType Directory -Force (Join-Path $HOME ".ssh") | Out-Null
  ssh-keygen -q -t ed25519 -N '""' -C "vio-monitor@$env:COMPUTERNAME" -f $key
}
Write-Host ""
Write-Host "Done.  Start: double-click windows\VIO Monitor.bat (drone 2), or 'VIO Monitor.bat 1' for drone 1."
if (Test-Path "$key.pub") {
  Write-Host "For the service buttons, have this public key added to the drones (~truf/.ssh/authorized_keys):"
  Get-Content "$key.pub"
}
