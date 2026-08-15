@echo off
echo.
echo ========================================
echo    ESP32 Robot - Serial Monitor
echo ========================================
echo.
echo Connecting to COM3 at 115200 baud...
echo Press Ctrl+C to exit
echo.

cd /d E:\E\esp32_platformio_project
C:\Users\as\AppData\Roaming\Python\Python311\Scripts\pio.exe device monitor --baud 115200

pause

