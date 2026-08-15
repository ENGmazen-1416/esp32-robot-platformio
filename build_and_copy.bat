@echo off
echo ========================================
echo ESP32 Build and Copy Firmware - RoboNoor2
echo ========================================
echo.

cd /d E:\Robonoor2\esp32_platformio_project2

echo [1/2] Building project...
python -m platformio run

if %ERRORLEVEL% NEQ 0 (
    echo.
    echo ❌ Build failed!
    pause
    exit /b 1
)

echo.
echo [2/2] Copying firmware.bin...
copy /Y ".pio\build\esp32dev\firmware.bin" "firmware.bin"

if %ERRORLEVEL% NEQ 0 (
    echo.
    echo ❌ Copy failed!
    pause
    exit /b 1
)

echo.
echo ========================================
echo ✅ Build and Copy Completed Successfully!
echo ========================================
echo.
echo Firmware location: E:\Robonoor2\esp32_platformio_project2\firmware.bin
echo.
echo Opening folder...
explorer /select,"E:\Robonoor2\esp32_platformio_project2\firmware.bin"
echo.
echo ========================================
echo Would you like to upload to ESP32?
echo ========================================
echo [1] Upload to ESP32
echo [Enter] Exit
echo.
set /p choice="Your choice: "

if "%choice%"=="1" (
    echo.
    echo [3/3] Uploading to ESP32...
    echo.
    python -m platformio run --target upload
    
    if %ERRORLEVEL% NEQ 0 (
        echo.
        echo ❌ Upload failed!
        echo Check if ESP32 is connected and COM port is correct.
        pause
        exit /b 1
    )
    
    echo.
    echo ========================================
    echo ✅ Upload Completed Successfully!
    echo ========================================
    echo.
)

echo.
echo Goodbye!
pause

