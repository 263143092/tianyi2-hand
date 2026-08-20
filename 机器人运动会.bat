@echo off
rem === Robot Games project launcher ===
rem Opens Windows Terminal in the project dir and starts Claude Code.
set "PROJ=C:\Users\TONY\Desktop\robot-games"
where wt >nul 2>nul
if %errorlevel%==0 goto WT
start "RobotGames" cmd /k "cd /d %PROJ% && claude"
exit /b 0
:WT
start "" wt -d "%PROJ%" cmd /k claude
exit /b 0
