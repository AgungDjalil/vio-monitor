@echo off
rem VIO Monitor on the same WiFi as the drones (TRUF 5G / TRUF 2.4G).
rem   "VIO Monitor.bat"          drone 2 (192.168.0.12)
rem   "VIO Monitor.bat" 1        drone 1 (192.168.0.11)
rem   "VIO Monitor.bat" 192.168.0.x
set HOST=%1
if "%HOST%"=="" set HOST=2
if "%HOST%"=="1" set HOST=192.168.0.11
if "%HOST%"=="2" set HOST=192.168.0.12
echo VIO Monitor -> %HOST% (UDP 9100)
echo If no data arrives: this WiFi must be a "Private" network in Windows and install_windows.ps1
echo must have added the firewall rule "VIO Monitor (UDP in)".
python "%~dp0..\vio_monitor.py" --host %HOST%
if errorlevel 1 pause
