@echo off
rem Runs every auto many times on the virtual robot, then opens a report. About 2 minutes.
rem Nothing here talks to the real robot. Options: see "Auto tester" in README.md.
set "JAVA_HOME=C:\Users\Public\wpilib\2026\jdk"
if not exist "%JAVA_HOME%" (
  echo WPILib 2026 is not installed at C:\Users\Public\wpilib\2026.
  pause
  exit /b 1
)
cd /d "%~dp0.."
if exist "build\auto-tester\report.html" del "build\auto-tester\report.html"
call "%CD%\gradlew.bat" testAutos -q --console=plain --args="--runs 10 %*"
if exist "build\auto-tester\report.html" start "" "build\auto-tester\report.html"
pause
