#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "sensors.h"
#include "bluetooth.h"
#include "ota.h"
#include "rf_remote.h"
#include "hall_sensors.h"
#include "lidar.h"
#include "odometry.h"
#include "led_strip.h"
#include "battery.h"

// ================================================================================================
// 🤖 ROBONOOR2 - MAIN PROGRAM
// ================================================================================================

// Global instances
MotorController motors;
SensorManager sensors;
BluetoothManager bluetooth;
OTAManager ota;
RFRemoteManager rfRemote;
HallSensors hallSensors;
LidarManager lidar;
Odometry odometry;
// ledStrip معرّف في led_strip.cpp (extern في led_strip.h)

unsigned long lastSensorBroadcast = 0;
const unsigned long SENSOR_BROADCAST_INTERVAL = 500; // إرسال بيانات الحساس كل 500ms

// Movement state broadcast
unsigned long lastMovementStateBroadcast = 0;
const unsigned long MOVEMENT_STATE_BROADCAST_INTERVAL = 500; // إرسال حالة الحركة كل 500ms
bool lastMovementState = false; // آخر حالة حركة تم إرسالها

// LiDAR auto-start
bool lidarAutoStarted = false;
const unsigned long LIDAR_AUTO_START_DELAY = 5000; // تشغيل LiDAR بعد 5 ثواني

// Relay auto-control
bool relayAutoStarted = false;
bool relayAutoStopped = false;
const unsigned long RELAY_AUTO_START_DELAY = 5000; // تشغيل الريلاي بعد 5 ثواني
const unsigned long RELAY_AUTO_DURATION = 5000; // مدة تشغيل الريلاي 5 ثواني
unsigned long relayStartTime = 0;

// LED brightness auto-control
bool ledBrightnessDimmed = false;
const unsigned long LED_DIM_DELAY = 60000; // تخفيف الإضاءة بعد دقيقة (60 ثانية)

// Buzzer volume control
int buzzerVolume = BUZZER_DEFAULT_VOLUME; // 0-255


void setup() {
    // تهيئة Serial
    Serial.begin(SERIAL_BAUD_RATE);
    delay(500);
    
    // 🔔 صفارة البدء (1 ثانية) - PWM
    ledcSetup(PWM_CHANNEL_BUZZER, BUZZER_FREQ, PWM_RESOLUTION);
    ledcAttachPin(BUZZER_PIN, PWM_CHANNEL_BUZZER);
    ledcWrite(PWM_CHANNEL_BUZZER, buzzerVolume);
    delay(1000);
    ledcWrite(PWM_CHANNEL_BUZZER, 0);
    
    Serial.println("\n");
    Serial.println("═══════════════════════════════════════");
    Serial.println("    🤖 ROBONOOR2 - STARTING UP");
    Serial.println("═══════════════════════════════════════");
    
    // تهيئة الريلاي
    pinMode(RELAY_1_PIN, OUTPUT);
    digitalWrite(RELAY_1_PIN, LOW);
    
    // تهيئة حساس البطارية
    batterySensor.begin(VOLTAGE_SENSOR_PIN);
    
    #if DEBUG_MODE
    Serial.println("✅ Extra GPIO initialized (Relay, Battery)");
    #endif
    
    // تهيئة الوحدات
    motors.begin();
    sensors.begin();
    bluetooth.begin();
    ota.begin();
    rfRemote.begin();
    hallSensors.begin();
    lidar.begin(LIDAR_RX, LIDAR_TX, LIDAR_MOTOR_PWM);
    ledStrip.begin();
    
    // تشغيل LED تلقائياً (أخضر - أقوى إضاءة)
    ledStrip.setBrightness(255);
    ledStrip.turnOn();
    ledStrip.setGreen();
    
    // تهيئة Odometry بمعلومات الروبوت
    // 52 نبضة/دورة، محيط 16 سم، مسافة بين العجلتين 16.5 سم
    odometry.begin(52.0, 16.0, 16.5);
    
    // ربط Hall Sensors مع المحركات (للقراءة فقط)
    motors.setHallSensors(&hallSensors);
    
    // إعداد BLE OTA (بعد تهيئة bluetooth)
    ota.setupBLEOTA(bluetooth.getServer());
    
  Serial.println("═══════════════════════════════════════");
    Serial.println("    ✅ SYSTEM READY");
    Serial.println("═══════════════════════════════════════\n");
}

void loop() {
    // 🔄 معالجة WiFi OTA (له الأولوية القصوى)
    if (ota.isWiFiOTAActive()) {
        // التحقق من timeout أولاً
        if (ota.checkOTATimeout()) {
            // تم إيقاف OTA تلقائياً - استمر في الكود العادي
            return;
        }
        
        ota.handleWiFiOTA();
        delay(1);
        return; // لا تنفذ باقي الكود في وضع WiFi OTA
    }
    
    // 🚫 إيقاف الحركة أثناء BLE OTA
    if (ota.isBLEOTAInProgress()) {
        motors.stop();
        delay(10);
    return;
  }
  
    // 🔌 تشغيل الريلاي تلقائياً بعد 5 ثواني لمدة 5 ثواني
    if (!relayAutoStarted && millis() >= RELAY_AUTO_START_DELAY) {
        relayAutoStarted = true;
        relayStartTime = millis();
        digitalWrite(RELAY_1_PIN, HIGH);  // تشغيل الريلاي
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("🔌 Relay Auto-Started (5 seconds ON)");
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // 🔌 إيقاف الريلاي بعد 5 ثواني من التشغيل
    if (relayAutoStarted && !relayAutoStopped && millis() - relayStartTime >= RELAY_AUTO_DURATION) {
        relayAutoStopped = true;
        digitalWrite(RELAY_1_PIN, LOW);  // إيقاف الريلاي
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("🔌 Relay Auto-Stopped after 5 seconds");
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // 📡 تشغيل LiDAR تلقائياً بعد 5 ثواني
    if (!lidarAutoStarted && millis() >= LIDAR_AUTO_START_DELAY) {
        lidarAutoStarted = true;
        lidar.enableDebugPrint(true);  // ✅ طباعة المسافات مفعّلة
        lidar.startScan();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("📡 LiDAR Auto-Started after 5 seconds");
        Serial.println("🔇 Debug printing OFF (use LIDAR_DEBUG_ON)");
        Serial.printf("🧠 Free Heap: %d bytes (%.1f KB)\n", ESP.getFreeHeap(), ESP.getFreeHeap()/1024.0);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // 🧠 مراقبة الذاكرة كل 10 ثواني
    #if DEBUG_MODE
    static unsigned long lastHeapCheck = 0;
    if(millis() - lastHeapCheck >= 10000) {
        lastHeapCheck = millis();
        uint32_t freeHeap = ESP.getFreeHeap();
        if(freeHeap < 30000) {  // تحذير إذا أقل من 30KB
            Serial.println("═══════════════════════════════════════");
            Serial.printf("⚠️  LOW MEMORY WARNING! Free Heap: %d bytes (%.1f KB)\n", freeHeap, freeHeap/1024.0);
            Serial.println("═══════════════════════════════════════");
        } else {
            Serial.printf("🧠 Memory OK: %d bytes (%.1f KB)\n", freeHeap, freeHeap/1024.0);
        }
    }
    #endif
  
    // ✅ أولوية 1: المحركات والنبضات
    motors.updatePulseMovement();
    
    // ✅ أولوية 2: Hall Sensors (يتم التحديث داخلياً)
    // (ISR-based, no update needed)
    
    // ✅ أولوية 2.5: Odometry - تحديث موقع الروبوت من النبضات
    long rightPulses = hallSensors.getRightCount();
    long leftPulses = hallSensors.getLeftCount();
    odometry.update(rightPulses, leftPulses);
    
    // تحديث موقع الروبوت في LiDAR Manager (للـ SLAM)
    float odomX, odomY, odomAngle;
    odometry.getPose(odomX, odomY, odomAngle);
    lidar.setPose(odomX, odomY, odomAngle);
    
    // ✅ أولوية 3: البلوتوث والأوامر
    bluetooth.handleCommands();
    
    // ✅ أولوية 4: الحساسات
    sensors.update();
    
    // ✅ أولوية 5: الريموت RF
    rfRemote.update();
    
    // ✅ أولوية 6: شريط LED (التأثيرات المتحركة)
    ledStrip.update();
    
    // 💡 تخفيف إضاءة LED بعد دقيقة
    if (!ledBrightnessDimmed && millis() >= LED_DIM_DELAY) {
        ledBrightnessDimmed = true;
        ledStrip.setBrightness(10);  // تخفيف الإضاءة إلى 10
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("💡 LED Brightness Dimmed to 10 after 1 minute");
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // ⚡ أولوية 7: تحديث حساس البطارية
    batterySensor.update();
    
    // 🚦 أولوية 8: إرسال حالة الحركة للتطبيق
    if (millis() - lastMovementStateBroadcast >= MOVEMENT_STATE_BROADCAST_INTERVAL) {
        lastMovementStateBroadcast = millis();
        
        bool currentMovementState = motors.isMoving();
        
        // إرسال فقط إذا تغيرت الحالة
        if (currentMovementState != lastMovementState) {
            lastMovementState = currentMovementState;
            
            if (currentMovementState) {
                bluetooth.sendMovementData("MOVING");
                #if DEBUG_MODE
                Serial.println("🚦 Movement State: MOVING");
                #endif
            } else {
                bluetooth.sendMovementData("STOPPED");
                #if DEBUG_MODE
                Serial.println("🚦 Movement State: STOPPED");
                #endif
            }
        }
    }
    
    // 📶 إرسال بيانات الحساس عبر BLE
    if (millis() - lastSensorBroadcast >= SENSOR_BROADCAST_INTERVAL) {
        int distance = sensors.getDistance();
        bluetooth.sendSensorData(distance);
        lastSensorBroadcast = millis();
    }
    
    // 📡 إرسال بيانات SLAM عند التفعيل (كل 1000ms للاستقرار)
    static unsigned long lastSlamBroadcast = 0;
    const unsigned long SLAM_BROADCAST_INTERVAL = 1000;  // 1 second for stability
    
    if (lidar.isStreaming() && millis() - lastSlamBroadcast >= SLAM_BROADCAST_INTERVAL) {
        String scanData = lidar.getAllScanPoints();
        bluetooth.sendMovementData(scanData);
        lastSlamBroadcast = millis();
    }
    
    // ✅ LiDAR يعمل على Core 1 منفصل! (لا نستدعي update() يدوياً)
    // الـ Task يعمل تلقائياً في الخلفية بدون تأثير على المحركات
    
    // ✅ أعط وقت للنظام والمهام الأخرى
    yield();
    
    delay(2); // 2ms - أعطى المحركات أولوية أعلى
}
