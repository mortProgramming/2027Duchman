@echo off
rem Opens VS Code on this project and the vault how-to, then AdvantageScope and the simulator.
rem VS Code and Obsidian go first so they don't cover AdvantageScope while it connects.
set "CODE=C:\Users\Public\wpilib\2026\vscode\Code.exe"
if exist "%CODE%" start "" "%CODE%" "%~dp0.."
start "" "obsidian://open?vault=MORT%%20Programming&file=How-tos%%2FVirtual%%20Dutchman%%20(simulation)"
rem Already running? Don't start a second simulator.
netstat -an | find ":5810 " | find "LISTENING" >nul && exit /b 0
call "%~dp0Start Virtual Robot.bat"