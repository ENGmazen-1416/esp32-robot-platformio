@echo off
echo.
echo ========================================
echo    ESP32 Robot - Quick Build
echo ========================================
echo.

cd /d E:\E\esp32_platformio_project

echo Building project...
echo.

pio run

if errorlevel 1 (
    echo.
    echo ❌ Build failed!
    echo Check errors above.
) else (
    echo.
    echo ✅ Build successful!
    echo.
    echo Next steps:
    echo   1. Upload: pio run -t upload
    echo   2. Monitor: pio device monitor
    echo   3. Or just run: upload.bat
)

echo.
pause

