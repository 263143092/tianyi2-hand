@echo off
chcp 65001 >nul
rem 机器人网络探测 - 双击即用版(等价于 bash tools/robot-net-scan.sh)
"D:\Program Files\Git\bin\bash.exe" -lc "cd /c/Users/TONY/Desktop/robot-games && bash tools/robot-net-scan.sh %*; echo; read -p '按回车退出...'"
