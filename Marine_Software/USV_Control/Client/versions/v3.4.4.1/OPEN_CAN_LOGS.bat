@echo off
setlocal
if defined USV_CAN_LOG_DIR (
  set "LOGDIR=%USV_CAN_LOG_DIR%"
) else (
  set "LOGDIR=%LOCALAPPDATA%\KIOST_USV\CAN_Diagnostics"
)
if not exist "%LOGDIR%" (
  echo No CAN diagnostics folder yet: "%LOGDIR%"
  pause
  exit /b 1
)
explorer "%LOGDIR%"
