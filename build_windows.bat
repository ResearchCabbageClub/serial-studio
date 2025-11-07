@echo off
setlocal enableextensions enabledelayedexpansion

REM Build a click-to-run Windows app (one-folder) via PyInstaller
REM Usage: build_windows.bat

python -m pip install --upgrade pip
python -m pip install -r requirements.txt pyinstaller

set APP_NAME=SerialStudioPy

pyinstaller ^
  --noconfirm ^
  --name "%APP_NAME%" ^
  --windowed ^
  --clean ^
  --collect-all pyqtgraph ^
  --collect-all PyQt6 ^
  --collect-all serial ^
  --collect-all numpy ^
  --hidden-import PyQt6.sip ^
  main.py

echo.
echo Build finished: dist\%APP_NAME%
echo Run with: dist\%APP_NAME%\%APP_NAME%.exe

endlocal

