#!/usr/bin/env bash
set -euo pipefail

# Build a click-to-run Linux app (one-folder) via PyInstaller
# Usage: ./build_linux.sh

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT="$HERE"
cd "$ROOT"

python3 -m pip install --upgrade pip
python3 -m pip install -r requirements.txt pyinstaller

APP_NAME="SerialStudioPy"

pyinstaller \
  --noconfirm \
  --name "$APP_NAME" \
  --windowed \
  --clean \
  --collect-all pyqtgraph \
  --collect-all PyQt6 \
  --collect-all serial \
  --collect-all numpy \
  --hidden-import PyQt6.sip \
  main.py

echo "\nBuild finished: dist/$APP_NAME"
echo "Run with: ./dist/$APP_NAME/$APP_NAME"

