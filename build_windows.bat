@echo off
REM Build a single-file Windows executable: dist\tlog_viewer.exe
cd /d "%~dp0"
py -3 -m venv .build-venv || python -m venv .build-venv
call .build-venv\Scripts\activate.bat
python -m pip install --upgrade pip pyinstaller
pyinstaller --noconfirm --onefile --windowed --name tlog_viewer --add-data "definitions;definitions" tlog_viewer.py
echo Built dist\tlog_viewer.exe
