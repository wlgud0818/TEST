@echo off
setlocal
cd /d "%~dp0"
python -m pip install -r requirements.txt pyinstaller
if errorlevel 1 (echo DEPENDENCY INSTALL FAILED & pause & exit /b 1)
python -m unittest discover -s tests -v
if errorlevel 1 (echo TEST FAILED - BUILD CANCELLED & pause & exit /b 1)
python -m PyInstaller --noconfirm --clean --onefile --windowed --name Navigation_Manual_v3_3_1 app.py
if errorlevel 1 (echo EXE BUILD FAILED & pause & exit /b 1)
echo EXE created: dist\Navigation_Manual_v3_3_1.exe
pause
