@echo off
cd /d "%~dp0"
echo ============================================================
echo  Stewart platform inverse kinematics - LIVE demo
echo  This sends REAL motion commands to the SMC-X24 controller
echo  at 192.168.15.201:7408. Make sure:
echo    - the platform is powered on and clear of obstructions
echo    - this PC's network is on 192.168.15.x (see MOVE_TO_NEW_PC_MANUAL.md)
echo  Press Ctrl+C at any time to stop.
echo ============================================================
echo.
pause
python run_demo.py --duration 30
echo.
echo Demo finished.
pause
