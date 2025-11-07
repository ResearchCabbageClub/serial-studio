Click-to-Run Builds (Ubuntu + Windows)

Prerequisites
- Python 3.10+ (same as development)
- A virtual environment is recommended
- On Windows: Visual C++ runtime is bundled by PyInstaller

Ubuntu (and most Linux)
1) Create venv and install deps
   python3 -m venv .venv
   source .venv/bin/activate
   pip install -r requirements.txt

2) Build the app (one-folder)
   chmod +x ./build_linux.sh
   ./build_linux.sh

3) Run the app
   ./dist/SerialStudioPy/SerialStudioPy

4) Optional desktop entry
   Create a .desktop file pointing Exec to the built binary if you want a launcher.

Windows 10/11
1) Create venv and install deps
   py -3 -m venv .venv
   .venv\Scripts\activate
   pip install -r requirements.txt

2) Build the app (one-folder)
   build_windows.bat

3) Run the app
   dist\SerialStudioPy\SerialStudioPy.exe

Notes
- We use a one-folder build. It starts reliably with Qt (PyQt6) on both platforms.
- If you prefer a single-file build, add --onefile to the PyInstaller command; startup may be slower.
- If your system theme/plugins cause Qt plugin errors, install libxcb and common Qt deps on Ubuntu.

