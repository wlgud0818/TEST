@echo off
setlocal
cd /d "%~dp0"
py -3 -m pip install -r requirements.txt
if errorlevel 1 goto :failed
py -3 -m pip install pyinstaller
if errorlevel 1 goto :failed
py -3 -m unittest discover -s tests -v
if errorlevel 1 goto :failed
py -3 -m PyInstaller --noconfirm --clean --onedir --windowed --name USV_Manual_Control_v3_3 --collect-all pyproj --collect-submodules PIL --hidden-import shapefile --collect-submodules ezdxf --collect-all cv2 app.py
if errorlevel 1 goto :failed
echo EXE folder: %~dp0dist\USV_Manual_Control_v3_3\
pause
exit /b 0
:failed
echo Installation, test or EXE build failed.
pause
exit /b 1
