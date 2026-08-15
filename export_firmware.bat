@echo off
echo.
echo ========================================
echo    ESP32 Robot - Export Firmware
echo ========================================
echo.

cd /d E:\E\esp32_platformio_project

echo Copying firmware.bin...
copy ".pio\build\esp32dev\firmware.bin" "firmware.bin" /Y

if exist "firmware.bin" (
    echo.
    echo ✅ Success! Firmware exported:
    echo    Location: E:\E\esp32_platformio_project\firmware.bin
    echo.
    
    for %%A in ("firmware.bin") do (
        echo    Size: %%~zA bytes (%%~zA / 1024 / 1024 MB)
    )
    
    echo.
    echo 📤 Use this file for:
    echo    - OTA Updates via WiFi
    echo    - OTA Updates via Bluetooth
    echo    - Cloud Updates
    echo.
) else (
    echo.
    echo ❌ Error: firmware.bin not found!
    echo    Make sure you built the project first: pio run
)

echo.
pause

