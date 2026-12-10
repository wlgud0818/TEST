@echo off
cd /d "%~dp0"
python -m pip install -r requirements.txt pyinstaller
if errorlevel 1 (pause & exit /b 1)
python -m unittest discover -s tests -v
if errorlevel 1 (pause & exit /b 1)
python -m PyInstaller --noconfirm --clean --onefile --windowed --name Navigation_Manual app.py
if errorlevel 1 (pause & exit /b 1)
echo EXE created: dist\Navigation_Manual.exe
pause
