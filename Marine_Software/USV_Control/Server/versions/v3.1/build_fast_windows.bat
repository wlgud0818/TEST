@echo off
setlocal
cd /d "%~dp0"
py -3 -m pip install --upgrade pyinstaller
if errorlevel 1 goto :failed
py -3 -m unittest discover -s tests -v
if errorlevel 1 goto :failed
py -3 -m PyInstaller --noconfirm --clean --onedir --windowed --name USV_Manual_Control_v3_1 app.py
if errorlevel 1 goto :failed
echo.
echo EXE folder generated: %~dp0dist\USV_Manual_Control_v3_1\
pause
exit /b 0
:failed
echo.
echo EXE build or unit tests failed.
pause
exit /b 1
