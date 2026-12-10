@echo off
setlocal
cd /d "%~dp0"
py -3 -m pip install -r requirements.txt
if errorlevel 1 goto :failed
echo Optional fast PyAV decoder setup...
py -3 -m pip install av
if errorlevel 1 echo [NOTICE] PyAV unavailable, OpenCV video backend remains supported.
py -3 -m pip install pyinstaller
if errorlevel 1 goto :failed
echo Running pre-build tests, including GeoTIFF test dependencies...
py -3 -m unittest discover -s tests -v
if errorlevel 1 goto :failed
set "AV_FLAG="
py -3 -c "import av" >nul 2>&1
if not errorlevel 1 set "AV_FLAG=--collect-all av"
py -3 -m PyInstaller --noconfirm --clean --onedir --windowed --name USV_Manual_Control_v3_5_2_1 --add-data "assets\kiost_header.png;assets" --add-data "assets\kiost_connection.png;assets" --collect-all pyproj --collect-submodules PIL --hidden-import shapefile --collect-submodules ezdxf --collect-all cv2 %AV_FLAG% app.py
if errorlevel 1 goto :failed
echo EXE folder: %~dp0dist\USV_Manual_Control_v3_5_2_1\
pause
exit /b 0
:failed
echo Installation, test or EXE build failed.
pause
exit /b 1
