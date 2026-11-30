@echo off
title MIRS2601 Map
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0MIRS.ps1" view
if errorlevel 1 pause
