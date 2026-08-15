#ifndef CONFIG_H
#define CONFIG_H

// ============================================
// 🤖 RoboMapper - Configuration
// ============================================

// 📡 RPLiDAR A1 Pins (UART2)
#define LIDAR_RX_PIN        16    // ESP32 RX ← LiDAR TX (أبيض)
#define LIDAR_TX_PIN        17    // ESP32 TX → LiDAR RX (أخضر)
#define LIDAR_MOTOR_PIN     5     // موتور دوران اللايدر (PWM)
#define LIDAR_BAUD_RATE     115200

// 📶 Wi-Fi Access Point
#define WIFI_SSID           "RoboMapper"
#define WIFI_PASS           "12345678"

// 🌐 Server Ports
#define TCP_PORT            8888  // بورت TCP للأندرويد
#define HTTP_PORT           80    // بورت HTTP لصفحة التشخيص

// 🔧 LiDAR Settings
#define MAX_SCAN_POINTS     360   // أقصى عدد نقاط لكل دورة
#define LIDAR_MOTOR_PWM_CH  4     // قناة PWM لموتور اللايدر
#define LIDAR_MOTOR_FREQ    25000 // تردد PWM
#define LIDAR_MOTOR_SPEED   180   // سرعة الموتور (0-255)

// 🐛 Debug
#define DEBUG_MODE          true
#define SERIAL_BAUD         115200

#endif
