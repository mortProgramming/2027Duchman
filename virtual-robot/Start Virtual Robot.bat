@echo off
rem Runs Dutchman's real code on this laptop, on the virtual mill carpet, and opens AdvantageScope.
rem Nothing here talks to the real robot. See README.md in this folder.
set "WPILIB=C:\Users\Public\wpilib\2026"
if not exist "%WPILIB%\jdk" (
  echo WPILib 2026 is not installed at %WPILIB%.
  pause
  exit /b 1
)
set "JAVA_HOME=%WPILIB%\jdk"
tasklist | find /i "AdvantageScope" >nul || start "" "%WPILIB%\advantagescope\AdvantageScope (WPILib).exe"
rem Connects AdvantageScope once the simulator is up.
start "" /b powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0connect.ps1"
cd /d "%~dp0.."
rem Tidy dark simulator window, the same every start. Controller settings (simgui-ds.json) are left alone.
copy /y "%~dp0simulator-window\*.json" "%CD%" >nul
call "%CD%\gradlew.bat" simulateJava
if errorlevel 1 pause
