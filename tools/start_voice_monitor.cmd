@echo off
cd /d "%~dp0.."
python tools\voice_monitor.py --left-id 5 --right-id 6 --open
if errorlevel 1 pause
