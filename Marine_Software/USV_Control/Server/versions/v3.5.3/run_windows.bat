@echo off
setlocal
cd /d "%~dp0"
py -3 -c "import PIL, cv2, pyproj, shapefile, ezdxf, requests" >nul 2>&1
if errorlevel 1 (
  echo First run: installing optional chart import packages...
  py -3 -m pip install -r requirements.txt
  if errorlevel 1 goto :failed
)
py -3 app.py
if errorlevel 1 goto :failed
exit /b 0
:failed
echo Python program could not start. Check Python installation and dependencies.
pause
exit /b 1
