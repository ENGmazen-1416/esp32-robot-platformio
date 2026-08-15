# 🤖 Agent Rules — ESP32 RoboMapper PlatformIO Project

These rules must be followed by all AI agents working on this project.

---

## 🗂️ Project Context

This is the **RoboMapper** ESP32-based robot project. It consists of two systems:
1. **ESP32 Firmware** (PlatformIO / C++) — handles LiDAR reading, motor control, OTA, TCP streaming
2. **Android App** (Kotlin) — located at `D:\SimpleButtonApp`, renders a real-time polar radar view

The GitHub remote is: `https://github.com/ENGmazen-1416/esp32-robot-platformio`
Branch: `master`
Working directory: `C:\Users\mz\Downloads\esp32_platformio_project2 (1)\esp32_platformio_project2`

---

## 📐 Architecture Constraints

### ESP32 Firmware
- **No dynamic `String` in hot loops** — always use fixed-size `char[]` buffers to prevent heap fragmentation
- **LiDAR angles are mirrored 180°** — this is intentional correction for physical sensor orientation; do NOT remove it
- **TCP streaming uses mini-batches of 15 points** via `tcpClient.write()` — do not revert to frame-based (`SCAN_START`/`SCAN_END`) streaming
- Key pin assignments are in `src/config.h`: LiDAR RX=16, TX=17, Motor=5, Motor speed=255
- LiDAR reader is a **non-blocking state machine** — keep it asynchronous; do not convert to blocking reads
- All FreeRTOS tasks must have clearly defined stack sizes — do not use unbounded stack allocations

### Android App
- IO reading and UI rendering run in **separate coroutines** — never merge them (causes freezing)
- `LidarMapView.kt` uses a fixed `FloatArray(360)` — one slot per degree; preserve this structure
- Target render rate is **60 FPS** via `delay(16L)` in the render loop
- Build with JDK 17 and the Android SDK at `D:\old\android_tools\`

---

## 🔧 Development Workflow Rules

### ✅ Git / Versioning
- **Every finalized feature or closed bug fix MUST be committed immediately** with a clear, descriptive message
- Commit message format: `<type>: <short description>` — e.g.:
  - `feat: add obstacle avoidance patrol mode`
  - `fix: resolve lidar angle wraparound at 360°`
  - `refactor: extract motor PID into separate module`
  - `docs: update pinout documentation`
- **Never commit compiled `.bin` firmware files** — they are excluded in `.gitignore`
- Push to `origin/master` after each logical batch of commits

### 🔨 Building
- ESP32: `Set-Location "<project_dir>"; pio run --target upload`
- Android APK: set `JAVA_HOME` to JDK 17 and `ANDROID_HOME` before running `gradlew.bat assembleDebug`

### 🧪 Testing Before Commit
- After any ESP32 firmware change, verify serial monitor output shows correct LiDAR readings
- After any Android change, test TCP connection and confirm radar renders without freezing

---

## 🚫 Do Not
- Do not use blocking delays in the LiDAR reading task
- Do not use Arduino `String` class inside ISR or tight loops
- Do not rename or restructure `src/config.h` pin definitions without updating all dependent files
- Do not bypass `.gitignore` to commit binary artifacts
- Do not merge IO and render coroutines in the Android app
