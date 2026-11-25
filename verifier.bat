@echo off
rem Verifie la carte deja flashee sans recompiler. Usage : verifier.bat [COMx] [radio]
setlocal
set "PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
set "PORT="
set "RADIO="
if not "%~1"=="" if /i not "%~1"=="radio" set "PORT=%~1"
if /i "%~1"=="radio" set "RADIO=--radio"
if /i "%~2"=="radio" set "RADIO=--radio"
"%PY%" "%~dp0tools\verify_board.py" %PORT% %RADIO%
endlocal
