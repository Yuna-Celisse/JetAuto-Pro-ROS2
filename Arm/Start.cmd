@echo off
cd /d "%~dp0"
uv run --python 3.12 --with PySide6-Essentials --with opencv-python-headless --with pyyaml python console_qt.py
if errorlevel 1 pause
