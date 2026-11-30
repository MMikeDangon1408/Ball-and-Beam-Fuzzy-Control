@echo off
setlocal
where matlab.exe >nul 2>&1
if %errorlevel% equ 0 (
    start "Ball and Beam" matlab.exe -sd "%~dp0." -r "BallBeamGUI"
    exit /b 0
)
set "BB_MATLAB=%ProgramFiles%\MATLAB\R2024b\bin\matlab.exe"
if exist "%BB_MATLAB%" (
    start "Ball and Beam" "%BB_MATLAB%" -sd "%~dp0." -r "BallBeamGUI"
    exit /b 0
)
echo MATLAB was not found. Open MATLAB, change to this folder, and run BallBeamGUI.
pause
