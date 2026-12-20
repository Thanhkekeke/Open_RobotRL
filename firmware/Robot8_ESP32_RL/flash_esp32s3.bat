@echo off
setlocal EnableExtensions
rem ============================================================
rem  flash_esp32s3.bat - Nap firmware Robot8 (ESP32-S3) TU build_bin
rem  KHONG compile lai (tru khi truyen them tham so "build").
rem  Dung:
rem    flash_esp32s3.bat COM7        -> nap ngay cong COM7 tu build_bin
rem    flash_esp32s3.bat             -> hien danh sach cong, nhap COM / Enter tu nhan dien
rem    flash_esp32s3.bat COM7 build  -> compile (arduino-cli) roi nap
rem ============================================================
set "FQBN=esp32:esp32:esp32s3:UploadSpeed=921600,USBMode=hwcdc,CDCOnBoot=default,MSCOnBoot=default,DFUOnBoot=default,UploadMode=default,CPUFreq=240,FlashMode=qio,FlashSize=4M,PartitionScheme=default,DebugLevel=none,PSRAM=disabled,LoopCore=1,EventsCore=1,EraseFlash=none,JTAGAdapter=default,ZigbeeMode=default"
set "HERE=%~dp0"
for %%D in ("%~dp0.") do set "SKETCH=%%~fD"
set "BINDIR=%HERE%build_bin"
set "PORT=%~1"
set "DOBUILD=%~2"

rem ---- tim arduino-cli: PATH -> Arduino IDE 2.x bundled ----
set "CLI="
for /f "delims=" %%I in ('where arduino-cli 2^>nul') do if not defined CLI set "CLI=%%I"
if not defined CLI if exist "%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" set "CLI=%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if not defined CLI if exist "%ProgramFiles%\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" set "CLI=%ProgramFiles%\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if not defined CLI if exist "%ProgramFiles(x86)%\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" set "CLI=%ProgramFiles(x86)%\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if not defined CLI (
  echo [LOI] Khong thay arduino-cli.exe. Cai Arduino IDE 2.x hoac Arduino CLI roi thu lai.
  pause
  exit /b 1
)

rem ---- config IDE (neu co) & thu vien FastAccelStepper ----
set CFG_ARG=
if exist "%USERPROFILE%\.arduinoIDE\arduino-cli.yaml" set CFG_ARG=--config-file "%USERPROFILE%\.arduinoIDE\arduino-cli.yaml"
set LIB_ARG=
if exist "%USERPROFILE%\Documents\Arduino\libraries\FastAccelStepper" set LIB_ARG=--libraries "%USERPROFILE%\Documents\Arduino\libraries"

if /i "%DOBUILD%"=="build" goto do_build
if not exist "%BINDIR%\Robot8_ESP32_RL.ino.bin" goto need_build
goto after_build

:need_build
echo [LOI] Chua co %BINDIR%\Robot8_ESP32_RL.ino.bin
echo       Chay lai: flash_esp32s3.bat COM7 build   (compile 1 lan roi nap)
pause
exit /b 1

:do_build
echo ============================================================
echo  COMPILE Robot8 ESP32-S3 (FQBN esp32:esp32:esp32s3)
echo ============================================================
"%CLI%" %CFG_ARG% compile --fqbn "%FQBN%" %LIB_ARG% --output-dir "%BINDIR%" "%SKETCH%"
if errorlevel 1 (
  echo [LOI] Compile that bai. Kiem tra core esp32:esp32 + thu vien FastAccelStepper.
  pause
  exit /b 1
)

:after_build
echo.
echo ============================================================
echo  Robot8 ESP32-S3 - NAP TU build_bin (khong compile lai)
echo ============================================================
echo.
echo ---- Cac cong COM dang cam ----
"%CLI%" %CFG_ARG% board list
echo.

if defined PORT goto do_upload

echo ---- Nhap cong COM ----
set "PORT="
set /p "PORT=Nhap cong COM (vd COM7), Enter de tu dong nhan dien: "
if "%PORT%"=="" goto auto_port
goto do_upload

:auto_port
"%CLI%" %CFG_ARG% board list > "%TEMP%\robot8_ports.txt" 2>nul
set "PORT="
for /f "tokens=1" %%A in ('findstr /i "COM" "%TEMP%\robot8_ports.txt" ^| findstr /i "esp32 USB CP210 CH340 Silicon JTAG"') do (
  if not defined PORT set "PORT=%%A"
)
if not defined PORT (
  echo [LOI] Khong tu nhan dien duoc cong ESP32-S3.
  echo       Cam lai USB / kiem tra driver roi chay: flash_esp32s3.bat COM7
  pause
  exit /b 1
)
echo [AUTO] Chon cong: %PORT%

:do_upload
echo.
echo ---- Nap: port=%PORT% ----
"%CLI%" %CFG_ARG% upload -p %PORT% --fqbn "%FQBN%" --input-dir "%BINDIR%"
if errorlevel 1 (
  echo.
  echo [LOI] Upload that bai. Kiem tra cong COM / driver / day USB roi thu lai.
  echo       Thu: flash_esp32s3.bat COM7
) else (
  echo.
  echo [OK] Upload xong. Xem Serial 115200: [WIFI] AP Robot8_RL IP=192.168.4.1
)
echo.
pause
endlocal
