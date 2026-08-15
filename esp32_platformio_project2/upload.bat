@echo off
echo.
echo ========================================
echo    ESP32 Robot - Quick Upload
echo ========================================
echo.

cd /d E:\E\esp32_platformio_project

echo [1/3] Building project...
pio run
if errorlevel 1 (
    echo.
    echo ❌ Build failed!
    pause
    exit /b 1
)

echo.
echo [2/3] Uploading to ESP32...
pio run -t upload
if errorlevel 1 (
    echo.
    echo ❌ Upload failed!
    echo.
    echo 💡 Tips:
    echo    - Check if ESP32 is connected
    echo    - Close Serial Monitor before upload
    echo    - Check COM port in platformio.ini
    pause
    exit /b 1
)

echo.
echo [3/3] Opening Serial Monitor...
echo (Press Ctrl+C to exit)
echo.
pio device monitor

pause

