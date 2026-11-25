@echo off
rem Compile, flashe l'ESP32 branche en USB puis verifie la carte. Usage : flash_et_verifier.bat [COMx] [radio]
rem Aucune trame reglementaire n'est emise. "radio" active un reseau neutre BALISE-TEST-XXXX pendant quelques secondes.
setlocal
set "PIOHOME=%USERPROFILE%\.platformio\penv\Scripts"
if not exist "%PIOHOME%\pio.exe" (
  echo PlatformIO introuvable dans %PIOHOME%. Installer l'extension PlatformIO de VS Code puis relancer.
  exit /b 1
)
set "PORT="
set "RADIO="
if not "%~1"=="" if /i not "%~1"=="radio" set "PORT=%~1"
if /i "%~1"=="radio" set "RADIO=--radio"
if /i "%~2"=="radio" set "RADIO=--radio"
echo === Peripheriques serie detectes ===
"%PIOHOME%\pio.exe" device list
echo.
if defined PORT (
  "%PIOHOME%\pio.exe" run -d "%~dp0firmware" -t upload --upload-port %PORT%
) else (
  "%PIOHOME%\pio.exe" run -d "%~dp0firmware" -t upload
)
if errorlevel 1 (
  echo.
  echo Echec de la compilation ou du flashage ^(voir ci-dessus^). Si plusieurs cartes sont branchees, indiquer le port : flash_et_verifier.bat COM5
  exit /b 1
)
timeout /t 3 /nobreak >nul
"%PIOHOME%\python.exe" "%~dp0tools\verify_board.py" %PORT% %RADIO%
endlocal
