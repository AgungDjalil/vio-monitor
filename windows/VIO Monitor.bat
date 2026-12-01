@echo off
rem VIO Monitor over the internet (through home-server).  Usage: "VIO Monitor.bat" [drone2]
set DRONE=%1
if "%DRONE%"=="" set DRONE=drone2
python "%~dp0..\vio_monitor.py" --relay %DRONE% --relay-key "%USERPROFILE%\.ssh\vio_relay_ed25519"
if errorlevel 1 pause
