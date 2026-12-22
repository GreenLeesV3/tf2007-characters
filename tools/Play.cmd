@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Run.ps1" -Mode lab -Character BumbleBee
if errorlevel 1 pause
