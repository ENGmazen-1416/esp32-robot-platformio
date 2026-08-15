#ifndef CONFIG_H
#define CONFIG_H

// ================================================================================================
// 🎯 ROBONOOR2 - CONFIGURATION FILE
// ================================================================================================

// 📶 BLE Configuration
#define BLE_DEVICE_NAME "Robot Iqraa"
#define MAX_BLE_CONNECTIONS 3  // دعم 3 أجهزة متصلة

// BLE Service & Characteristic UUIDs
#define MOVEMENT_SERVICE_UUID    "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define MOVEMENT_CHAR_UUID       "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define SENSOR_SERVICE_UUID      "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define SENSOR_CHAR_UUID         "6e400002-b5a3-f393-e0a9-e50e24dcca9e"

// OTA Service UUIDs
#define OTA_SERVICE_UUID         "8ec90001-f315-4f60-9fb8-838830daea50"
#define OTA_DATA_CHAR_UUID       "8ec90002-f315-4f60-9fb8-838830daea50"
#define OTA_CONTROL_CHAR_UUID    "8ec90003-f315-4f60-9fb8-838830daea50"

// 📶 WiFi OTA Configuration
#define WIFI_AP_SSID             "RoboNoor2-OTA"
#define WIFI_AP_PASSWORD         "12345678"
#define OTA_SERVER_PORT          80

// 🔌 GPIO Pins - Motors
#define MOTOR_RIGHT_DIR          25
#define MOTOR_RIGHT_PWM          26
#define MOTOR_LEFT_DIR           27
#define MOTOR_LEFT_PWM           14

// 📏 GPIO Pins - Ultrasonic Sensor (Front)
#define ULTRASONIC_TRIG          32  // تم التغيير - كان 16
#define ULTRASONIC_ECHO          33  // تم التغيير - كان 17

// 📡 GPIO Pins - RF Remote Receiver
#define RF_RECEIVER_PIN          2   // جهاز استقبال 433MHz

// 🧲 GPIO Pins - Hall Sensors (Encoders)
#define HALL_RIGHT_A             15  // يمين - قناة A (تم التغيير للاختبار)
#define HALL_RIGHT_B             4   // يمين - قناة B (تم التغيير للاختبار)
#define HALL_LEFT_A              18  // يسار - قناة A
#define HALL_LEFT_B              19  // يسار - قناة B

// 📡 GPIO Pins - RPLiDAR A1
#define LIDAR_RX                 16  // UART2 RX (LiDAR TX - أبيض)
#define LIDAR_TX                 17  // UART2 TX (LiDAR RX - أخضر)
#define LIDAR_MOTOR_PWM          5   // موتور LiDAR ✅ (بعيد عن محركات الروبوت!)

// 💡 GPIO Pins - LED Strip (WS2812B/NeoPixel)
#define LED_STRIP_PIN            13  // شريط LED (NeoPixel)

// 🔌 GPIO Pins - Relay & Buzzer
#define RELAY_1_PIN              22  // ريلاي 1
#define BUZZER_PIN               12  // جرس (صفارة البدء)

// ⚡ GPIO Pins - Voltage Sensor (ADC)
#define VOLTAGE_SENSOR_PIN       35  // قراءة الفولت (Input Only - ADC1)

// ⚡ Voltage Sensor Settings (مقسم الجهد)
#define VOLTAGE_R1               220000.0  // 220kΩ
#define VOLTAGE_R2               10000.0   // 10kΩ
#define VOLTAGE_VREF             3.3       // جهد المرجع
#define VOLTAGE_SAMPLES          20        // عدد العينات للقراءة
#define VOLTAGE_CALIBRATION      1.29      // معامل المعايرة
#define VOLTAGE_ALPHA            0.5       // معامل الفلتر
#define LED_STRIP_COUNT          60  // عدد الـ LEDs في الشريط
#define LED_STRIP_BRIGHTNESS     50  // شدة الإضاءة الافتراضية (0-255)

// ⚙️ Motor PWM Settings
#define PWM_FREQ                 15000  // تردد PWM: 15kHz
#define PWM_RESOLUTION           8      // دقة 8-bit (0-255)
#define PWM_CHANNEL_RIGHT        0      // قناة محرك يمين (Timer 0)
#define PWM_CHANNEL_LEFT         1      // قناة محرك يسار (Timer 0)
#define PWM_CHANNEL_LIDAR        8      // قناة موتور LiDAR (Timer 1 - منفصل!) ✅
#define PWM_CHANNEL_BUZZER       2      // قناة الجرس (Timer 0)

// 🔔 Buzzer Settings
#define BUZZER_FREQ              2000   // تردد صوت الجرس: 2kHz
#define BUZZER_DEFAULT_VOLUME    128    // مستوى الصوت الافتراضي (0-255)

// ⚙️ Motor Speed Settings
#define DEFAULT_SPEED            80   // السرعة الافتراضية (0-255)
#define MIN_SPEED                50   // الحد الأدنى للسرعة
#define MAX_SPEED                255  // الحد الأقصى للسرعة

// ⚙️ Motor Direction Settings (المحركات متقابلة!)
#define FORWARD_RIGHT_DIR        HIGH  // اتجاه محرك يمين للأمام
#define FORWARD_LEFT_DIR         LOW   // اتجاه محرك يسار للأمام (معكوس!)
#define BACKWARD_RIGHT_DIR       LOW   // اتجاه محرك يمين للخلف
#define BACKWARD_LEFT_DIR        HIGH  // اتجاه محرك يسار للخلف (معكوس!)

// 📏 Sensor Settings
#define SENSOR_UPDATE_INTERVAL   30   // تحديث الحساس كل 30ms (أسرع ما يمكن!)
#define MAX_DISTANCE             400  // أقصى مسافة للحساس (cm)

// 📡 RF Remote Settings
#define RF_LEARNING_TIMEOUT        15000  // مهلة التعليم: 15 ثانية لكل زر
#define RF_DEBOUNCE_TIME           800    // منع الضغطات السريعة: 800ms
#define RF_REMOTE_COUNT            2      // دعم ريموتين
#define RF_COMMAND_TIMEOUT         300    // مهلة الإيقاف التلقائي: 300ms

// 🔧 Manual Motor Calibration (معايرة يدوية)
#define EEPROM_RIGHT_MULTIPLIER    200    // عنوان حفظ نسبة محرك يمين
#define EEPROM_LEFT_MULTIPLIER     204    // عنوان حفظ نسبة محرك يسار
#define DEFAULT_MOTOR_MULTIPLIER   1.0    // القيمة الافتراضية

// 💾 EEPROM Addresses for Remote 1
#define EEPROM_REMOTE1_FORWARD         8
#define EEPROM_REMOTE1_BACKWARD        12
#define EEPROM_REMOTE1_LEFT            16
#define EEPROM_REMOTE1_RIGHT           20
#define EEPROM_REMOTE1_FORWARD_RIGHT   136
#define EEPROM_REMOTE1_FORWARD_LEFT    140
#define EEPROM_REMOTE1_BACKWARD_RIGHT  144
#define EEPROM_REMOTE1_BACKWARD_LEFT   148

// 💾 EEPROM Addresses for Remote 2
#define EEPROM_REMOTE2_FORWARD         24
#define EEPROM_REMOTE2_BACKWARD        28
#define EEPROM_REMOTE2_LEFT            32
#define EEPROM_REMOTE2_RIGHT           36
#define EEPROM_REMOTE2_FORWARD_RIGHT   152
#define EEPROM_REMOTE2_FORWARD_LEFT    156
#define EEPROM_REMOTE2_BACKWARD_RIGHT  160
#define EEPROM_REMOTE2_BACKWARD_LEFT   164

// 🐛 Debug Mode
#define DEBUG_MODE               true
#define SERIAL_BAUD_RATE         115200

#endif

