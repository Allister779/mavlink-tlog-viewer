#!/usr/bin/env bash
# Build a single-file Linux executable: dist/tlog_viewer
set -euo pipefail
cd "$(dirname "$0")"
python3 -m venv .build-venv
. .build-venv/bin/activate
pip install --upgrade pip pyinstaller
pyinstaller --noconfirm --onefile --windowed --name tlog_viewer \
    --add-data "definitions:definitions" tlog_viewer.py
echo "Built dist/tlog_viewer"
