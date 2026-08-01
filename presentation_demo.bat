@echo off
cd /d "%~dp0"
echo ============================================================
echo  Stewart platform inverse kinematics - interactive demo
echo  (offline: no controller/network needed)
echo  Drag the 6 actuator sliders by hand, or click "Sine demo"
echo  to play the canned animation.
echo ============================================================
echo.
python interactive_demo.py
echo.
echo Demo finished.
pause
