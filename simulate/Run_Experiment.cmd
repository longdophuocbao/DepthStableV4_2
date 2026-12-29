@echo off
cd /d "%~dp0"
python zed_bridge.py
if errorlevel 1 pause
