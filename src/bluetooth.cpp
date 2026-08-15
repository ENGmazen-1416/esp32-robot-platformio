#include "bluetooth.h"
#include "config.h"
#include "motors.h"
#include "sensors.h"
#include "ota.h"
#include "rf_remote.h"
#include "hall_sensors.h"
#include "lidar.h"
#include "odometry.h"
#include "led_strip.h"
#include "battery.h"

// ================================================================================================
// 📶 BLUETOOTH IMPLEMENTATION
// ================================================================================================

// External references
extern MotorController motors;
extern SensorManager sensors;
extern OTAManager ota;
extern RFRemoteManager rfRemote;
extern HallSensors hallSensors;
extern LidarManager lidar;
extern Odometry odometry;
extern LEDStripController ledStrip;
extern int buzzerVolume; // من main.cpp

// ================================================================================================
// 🔗 BLE Server Callbacks - Multiple Connections
// ================================================================================================
class ServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        bluetooth.incrementConnections();
        
        #if DEBUG_MODE
        Serial.printf("📱 Device connected - Total: %d/%d\n", 
                     bluetooth.getConnectedDevices(), MAX_BLE_CONNECTIONS);
        #endif
        
        // إذا لم نصل للحد الأقصى، استمر في الإعلان
        if (bluetooth.getConnectedDevices() < MAX_BLE_CONNECTIONS) {
            BLEDevice::startAdvertising();
        }
    }
    
    void onDisconnect(BLEServer* pServer) {
        bluetooth.decrementConnections();
        
        #if DEBUG_MODE
        Serial.printf("📴 Device disconnected - Total: %d/%d\n", 
                     bluetooth.getConnectedDevices(), MAX_BLE_CONNECTIONS);
        #endif
        
        // إعادة تفعيل الإعلان
        BLEDevice::startAdvertising();
    }
};

// ================================================================================================
// 📝 Movement Characteristic Callbacks
// ================================================================================================
class MovementCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pCharacteristic) {
        String cmd = pCharacteristic->getValue().c_str();
        bluetooth.processCommand(cmd);
    }
};

// ================================================================================================
// 🏗️ BluetoothManager Implementation
// ================================================================================================

BluetoothManager::BluetoothManager() {
    pServer = nullptr;
    movementChar = nullptr;
    sensorChar = nullptr;
    connectedDevices = 0;
}

void BluetoothManager::begin() {
    // تهيئة BLE
    BLEDevice::init(BLE_DEVICE_NAME);
    
    // إنشاء BLE Server
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks());
    
    // إنشاء Movement Service
    BLEService* movementService = pServer->createService(MOVEMENT_SERVICE_UUID);
    movementChar = movementService->createCharacteristic(
        MOVEMENT_CHAR_UUID,
        BLECharacteristic::PROPERTY_READ | 
        BLECharacteristic::PROPERTY_WRITE |
        BLECharacteristic::PROPERTY_NOTIFY
    );
    movementChar->setCallbacks(new MovementCallbacks());
    movementChar->addDescriptor(new BLE2902());
    movementService->start();
    
    // إنشاء Sensor Service
    BLEService* sensorService = pServer->createService(SENSOR_SERVICE_UUID);
    sensorChar = sensorService->createCharacteristic(
        SENSOR_CHAR_UUID,
        BLECharacteristic::PROPERTY_READ | 
        BLECharacteristic::PROPERTY_NOTIFY
    );
    sensorChar->addDescriptor(new BLE2902());
    sensorService->start();
    
    // بدء الإعلان
    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(MOVEMENT_SERVICE_UUID);
    pAdvertising->addServiceUUID(SENSOR_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMaxPreferred(0x12);
    BLEDevice::startAdvertising();
    
    #if DEBUG_MODE
    Serial.println("✅ BLE initialized - Multiple connections enabled");
    Serial.printf("📶 Device name: %s\n", BLE_DEVICE_NAME);
    Serial.printf("🔗 Max connections: %d\n", MAX_BLE_CONNECTIONS);
    #endif
}

void BluetoothManager::handleCommands() {
    // هذه الدالة للمعالجة الإضافية إذا لزم الأمر
    // الأوامر تُعالج مباشرة في Callbacks
}

void BluetoothManager::sendSensorData(int distance) {
    if (connectedDevices > 0 && sensorChar != nullptr) {
        String data = String(distance);
        sensorChar->setValue(data.c_str());
        sensorChar->notify();
    }
}

void BluetoothManager::sendMovementData(String data) {
    if (connectedDevices > 0 && movementChar != nullptr) {
        movementChar->setValue(data.c_str());
        movementChar->notify();
    }
}

int BluetoothManager::getConnectedDevices() {
    return connectedDevices;
}

BLEServer* BluetoothManager::getServer() {
    return pServer;
}

void BluetoothManager::incrementConnections() {
    if (connectedDevices < MAX_BLE_CONNECTIONS) {
        connectedDevices++;
    }
}

void BluetoothManager::decrementConnections() {
    if (connectedDevices > 0) {
        connectedDevices--;
    }
}

void BluetoothManager::processCommand(String cmd) {
    #if DEBUG_MODE
    Serial.printf("📩 Command received: %s\n", cmd.c_str());
    #endif
    
    // ============ أوامر الحركة الأساسية (4 اتجاهات) ============
    if (cmd == "w") {
        motors.forward();
    }
    else if (cmd == "s") {
        motors.backward();
    }
    else if (cmd == "a") {
        motors.turnLeft();
    }
    else if (cmd == "d") {
        motors.turnRight();
    }
    else if (cmd == "n") {
        motors.stopPath();  // إيقاف كامل (مسار + حركة)
    }
    else if (cmd == "BRAKE" || cmd == "brake") {
        motors.brake();
        
        #if DEBUG_MODE
        Serial.println("🛑 Active brake applied");
        #endif
    }
    
    // ============ أوامر الحركة القطرية (4 اتجاهات) ============
    else if (cmd == "wr") {
        motors.forwardRight();  // قطري أمامي يمين
    }
    else if (cmd == "wl") {
        motors.forwardLeft();   // قطري أمامي يسار
    }
    else if (cmd == "sr") {
        motors.backwardRight(); // قطري خلفي يمين
    }
    else if (cmd == "sl") {
        motors.backwardLeft();  // قطري خلفي يسار
    }
    
    // ============ أوامر السرعة ============
    else if (cmd.startsWith("SPEED:")) {
        int speed = cmd.substring(6).toInt();
        motors.setSpeed(speed);
        
        #if DEBUG_MODE
        Serial.printf("⚡ Speed set to: %d\n", speed);
        #endif
    }
    
    // ============ أوامر معايرة الاتجاهات ============
    else if (cmd.startsWith("CALIBRATE:")) {
        // مثال: CALIBRATE:1,1,0,0
        // forwardRight, forwardLeft, backwardRight, backwardLeft
        String params = cmd.substring(10);
        int comma1 = params.indexOf(',');
        int comma2 = params.indexOf(',', comma1 + 1);
        int comma3 = params.indexOf(',', comma2 + 1);
        
        if (comma1 > 0 && comma2 > 0 && comma3 > 0) {
            bool fwdR = params.substring(0, comma1).toInt();
            bool fwdL = params.substring(comma1 + 1, comma2).toInt();
            bool bwdR = params.substring(comma2 + 1, comma3).toInt();
            bool bwdL = params.substring(comma3 + 1).toInt();
            
            motors.setDirections(fwdR, fwdL, bwdR, bwdL);
            
            #if DEBUG_MODE
            Serial.println("🔧 Calibration applied");
            #endif
        }
    }
    
    // ============ أمر تفعيل OTA ============
    else if (cmd == "OTA:START") {
        #if DEBUG_MODE
        Serial.println("🔄 OTA activation requested");
        #endif
        
        // إيقاف المحركات للأمان
        motors.stop();
        
        // تفعيل WiFi OTA
        ota.startWiFiOTA();
    }
    
    // ============ أوامر الريموت RF ============
    else if (cmd == "reset_remote" || cmd == "RESET_REMOTE") {
        rfRemote.startLearning(1);
        #if DEBUG_MODE
        Serial.println("📡 Starting Remote 1 learning mode");
        #endif
    }
    else if (cmd == "reset_remote2" || cmd == "RESET_REMOTE2") {
        rfRemote.startLearning(2);
        #if DEBUG_MODE
        Serial.println("📡 Starting Remote 2 learning mode");
        #endif
    }
    else if (cmd == "clear_remote1" || cmd == "CLEAR_REMOTE1") {
        rfRemote.clearRemote(1);
        #if DEBUG_MODE
        Serial.println("🗑️ Remote 1 cleared");
        #endif
    }
    else if (cmd == "clear_remote2" || cmd == "CLEAR_REMOTE2") {
        rfRemote.clearRemote(2);
        #if DEBUG_MODE
        Serial.println("🗑️ Remote 2 cleared");
        #endif
    }
    else if (cmd == "show_remote" || cmd == "SHOW_REMOTE") {
        rfRemote.showRemoteCodes(1);
        rfRemote.showRemoteCodes(2);
    }
    
    // ============ أوامر Hall Sensors ============
    else if (cmd == "RESET_PULSES") {
        hallSensors.resetCounts();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("🔄 Hall Sensors Reset!");
        Serial.println("   Right: 0 pulses");
        Serial.println("   Left: 0 pulses");
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd == "RESET_HALL" || cmd == "reset_hall") {
        hallSensors.resetCounts();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("🔄 Hall Sensors Reset!");
        Serial.println("   Right: 0 pulses");
        Serial.println("   Left: 0 pulses");
        Serial.println("═══════════════════════════════════════");
        Serial.println("⏳ Waiting 15 seconds...");
        Serial.println("💡 Rotate wheel manually NOW!");
        #endif
        
        // انتظار 15 ثانية
        delay(15000);
        
        // قراءة النبضات
        long rightPulses = hallSensors.getRightCount();
        long leftPulses = hallSensors.getLeftCount();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("✅ Test Complete!");
        Serial.println("📊 Hall Sensors Count:");
        Serial.printf("   Right: %ld pulses\n", rightPulses);
        Serial.printf("   Left: %ld pulses\n", leftPulses);
        
        // حساب المتوسط
        long avgPulses = (rightPulses + leftPulses) / 2;
        Serial.println("───────────────────────────────────────");
        Serial.printf("📈 Average: %ld pulses per rotation\n", avgPulses);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd == "GET_PULSES" || cmd == "READ_PULSES") {
        long rightPulses = hallSensors.getRightCount();
        long leftPulses = hallSensors.getLeftCount();
        
        // إرسال البيانات للتطبيق
        String msg = "PULSES:R=" + String(rightPulses) + ",L=" + String(leftPulses);
        movementChar->setValue(msg.c_str());
        movementChar->notify();
            
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("📊 Hall Sensors Count:");
        Serial.printf("   Right: %ld pulses\n", rightPulses);
        Serial.printf("   Left: %ld pulses\n", leftPulses);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // ============ أوامر الحركة بالنبضات ============
    else if (cmd.startsWith("MOVE_PULSES:")) {
        // مثال: MOVE_PULSES:100,0  (100 نبضة، اتجاه 0=أمام)
        String params = cmd.substring(12);
        int commaIndex = params.indexOf(',');
        
        if (commaIndex > 0) {
            int pulses = params.substring(0, commaIndex).toInt();
            int direction = params.substring(commaIndex + 1).toInt();
            
            motors.moveByPulses(pulses, direction);
            
            #if DEBUG_MODE
            Serial.printf("📍 Move by pulses: %d pulses, direction: %d\n", pulses, direction);
            #endif
        }
    }
    else if (cmd == "STOP_PULSE_MOVEMENT") {
        motors.stopPulseMovement();
        
        #if DEBUG_MODE
        Serial.println("⏹️ Pulse movement stopped");
        #endif
    }
    
    // ============ أوامر المسار المتسلسل ============
    else if (cmd.startsWith("PATH_ADD:")) {
        // مثال: PATH_ADD:100,0  (100 نبضة، اتجاه 0=أمام)
        String params = cmd.substring(9);
        int commaIndex = params.indexOf(',');
        
        if (commaIndex > 0) {
            int pulses = params.substring(0, commaIndex).toInt();
            int direction = params.substring(commaIndex + 1).toInt();
            
            motors.addPathStep(pulses, direction);
            
            #if DEBUG_MODE
            Serial.printf("➕ Path step added: %d pulses, direction: %d\n", pulses, direction);
            #endif
        }
    }
    else if (cmd == "PATH_START") {
        motors.startPath();
        
        #if DEBUG_MODE
        Serial.println("🗺️ Path execution started");
        #endif
    }
    else if (cmd == "PATH_STOP") {
        motors.stopPath();
        
        #if DEBUG_MODE
        Serial.println("⏹️ Path execution stopped");
        #endif
    }
    else if (cmd == "PATH_CLEAR") {
        motors.clearPath();
        
        #if DEBUG_MODE
        Serial.println("🗑️ Path cleared");
        #endif
    }
    else if (cmd == "PATH_REPEAT_ON") {
        motors.setPathRepeat(true);
        
        #if DEBUG_MODE
        Serial.println("🔁 Path repeat ENABLED");
        #endif
    }
    else if (cmd == "PATH_REPEAT_OFF") {
        motors.setPathRepeat(false);
        
        #if DEBUG_MODE
        Serial.println("🔁 Path repeat DISABLED");
        #endif
    }
    else if (cmd == "PATH_PAUSE") {
        motors.pausePath();
        
        #if DEBUG_MODE
        Serial.println("⏸️ Path paused");
        #endif
    }
    else if (cmd == "PATH_RESUME") {
        motors.resumePath();
        
        #if DEBUG_MODE
        Serial.println("▶️ Path resumed");
        #endif
    }
    else if (cmd == "BRAKE_ON") {
        motors.enableBrake(true);
        
        #if DEBUG_MODE
        Serial.println("🛑 Active brake ENABLED");
        #endif
    }
    else if (cmd == "BRAKE_OFF") {
        motors.enableBrake(false);
        
        #if DEBUG_MODE
        Serial.println("🛑 Active brake DISABLED");
        #endif
    }
    
    // ============ أوامر المعايرة اليدوية للمحركات ============
    else if (cmd.startsWith("MOTOR_RIGHT:")) {
        // مثال: MOTOR_RIGHT:0.95
        float multiplier = cmd.substring(12).toFloat();
        motors.setRightMultiplier(multiplier);
            
            #if DEBUG_MODE
        Serial.printf("🔧 Right Motor Multiplier: %.2f\n", multiplier);
            #endif
    }
    else if (cmd.startsWith("MOTOR_LEFT:")) {
        // مثال: MOTOR_LEFT:1.05
        float multiplier = cmd.substring(11).toFloat();
        motors.setLeftMultiplier(multiplier);
        
        #if DEBUG_MODE
        Serial.printf("🔧 Left Motor Multiplier: %.2f\n", multiplier);
        #endif
    }
    else if (cmd == "MOTOR_SAVE" || cmd == "motor_save") {
        motors.saveMotorCalibration();
    
        #if DEBUG_MODE
        Serial.println("💾 Motor calibration saved!");
        Serial.printf("   Right: %.2f, Left: %.2f\n", motors.getRightMultiplier(), motors.getLeftMultiplier());
        #endif
    }
    else if (cmd == "MOTOR_RESET" || cmd == "motor_reset") {
        motors.resetMotorCalibration();
            
            #if DEBUG_MODE
        Serial.println("🔄 Motor calibration reset to 1.0");
            #endif
        }
    else if (cmd == "MOTOR_INFO" || cmd == "motor_info") {
        #if DEBUG_MODE
        Serial.println("ℹ️ Motor Calibration Info:");
        Serial.printf("   Right Multiplier: %.2f\n", motors.getRightMultiplier());
        Serial.printf("   Left Multiplier: %.2f\n", motors.getLeftMultiplier());
        #endif
    }
    
    // ============ أوامر التصحيح الدوري للانحراف ============
    else if (cmd == "DRIFT_RIGHT" || cmd == "drift_right") {
        motors.setDriftCorrection(1);  // انحراف يمين
        
        #if DEBUG_MODE
        Serial.println("🧭 Drift correction set to RIGHT");
        #endif
    }
    else if (cmd == "DRIFT_LEFT" || cmd == "drift_left") {
        motors.setDriftCorrection(2);  // انحراف يسار
        
        #if DEBUG_MODE
        Serial.println("🧭 Drift correction set to LEFT");
        #endif
    }
    else if (cmd == "DRIFT_OFF" || cmd == "drift_off") {
        motors.setDriftCorrection(0);  // إيقاف
        
        #if DEBUG_MODE
        Serial.println("🧭 Drift correction disabled");
        #endif
    }
    else if (cmd.startsWith("DRIFT_INTERVAL:")) {
        // مثال: DRIFT_INTERVAL:3000 (3 ثواني)
        int intervalMs = cmd.substring(15).toInt();
        motors.setDriftInterval(intervalMs);
        
        #if DEBUG_MODE
        Serial.printf("🧭 Drift correction interval set to: %d ms (%.1f sec)\n", intervalMs, intervalMs/1000.0);
        #endif
    }
    else if (cmd == "DRIFT_INFO" || cmd == "drift_info") {
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("ℹ️ Drift Correction Info:");
        int dir = motors.getDriftDirection();
        Serial.printf("   Direction: %s\n", dir == 0 ? "OFF" : (dir == 1 ? "RIGHT" : "LEFT"));
        Serial.printf("   Interval: %d ms (%.1f sec)\n", motors.getDriftInterval(), motors.getDriftInterval()/1000.0);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // ============ أوامر التصحيح الديناميكي ============
    else if (cmd == "DYNAMIC_ON" || cmd == "dynamic_on") {
        motors.enableDynamicCorrection(true);
        
        #if DEBUG_MODE
        Serial.println("🎯 Dynamic correction enabled");
        #endif
    }
    else if (cmd == "DYNAMIC_OFF" || cmd == "dynamic_off") {
        motors.enableDynamicCorrection(false);
        
        #if DEBUG_MODE
        Serial.println("🎯 Dynamic correction disabled");
        #endif
    }
    else if (cmd == "DYNAMIC_INFO" || cmd == "dynamic_info") {
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("ℹ️ Dynamic Correction Info:");
        Serial.printf("   Status: %s\n", motors.isDynamicCorrectionEnabled() ? "ON" : "OFF");
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // ============ أوامر قوة الفرملة ============
    else if (cmd.startsWith("BRAKE_POWER:")) {
        int power = cmd.substring(12).toInt();
        motors.setBrakePower(power);
        
        #if DEBUG_MODE
        Serial.printf("🛑 Brake power set to: %d\n", power);
        #endif
    }
    
    // ============ أوامر LiDAR ============
    else if (cmd == "LIDAR_START" || cmd == "lidar_start") {
        if(lidar.startScan()) {
            #if DEBUG_MODE
            Serial.println("📡 LiDAR scan started");
            #endif
        } else {
            #if DEBUG_MODE
            Serial.println("❌ LiDAR start failed");
            #endif
        }
    }
    else if (cmd == "LIDAR_STOP" || cmd == "lidar_stop") {
        lidar.stopScan();
        
        #if DEBUG_MODE
        Serial.println("⛔ LiDAR scan stopped");
        #endif
    }
    else if (cmd.startsWith("LIDAR_SPEED:")) {
        // مثال: LIDAR_SPEED:200
        int speed = cmd.substring(12).toInt();
        lidar.setMotorSpeed(speed);
        
        #if DEBUG_MODE
        Serial.printf("📡 LiDAR motor speed: %d\n", speed);
        #endif
    }
    else if (cmd == "LIDAR_STATUS" || cmd == "lidar_status") {
        String status = lidar.getStatus();
        
        // إرسال للتطبيق
        movementChar->setValue(status.c_str());
        movementChar->notify();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("📡 LiDAR Status:");
        Serial.println(status);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd == "LIDAR_DATA" || cmd == "lidar_data") {
        // إرسال بيانات المناطق
        String data = "LIDAR:F=" + String((int)lidar.getFrontDistance()) + 
                     ",R=" + String((int)lidar.getRightDistance()) + 
                     ",L=" + String((int)lidar.getLeftDistance());
        
        movementChar->setValue(data.c_str());
        movementChar->notify();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("📡 LiDAR Zone Distances:");
        Serial.printf("   Front (0°):   %.1f cm\n", lidar.getFrontDistance());
        Serial.printf("   Right (90°):  %.1f cm\n", lidar.getRightDistance());
        Serial.printf("   Left (270°):  %.1f cm\n", lidar.getLeftDistance());
        Serial.printf("   Range: %.1f - %.1f cm\n", lidar.getMinDistance(), lidar.getMaxDistance());
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd.startsWith("LIDAR_ANGLE:")) {
        // مثال: LIDAR_ANGLE:45 - قراءة مسافة عند زاوية محددة
        int angle = cmd.substring(12).toInt();
        float distance = lidar.getDistanceAtAngle(angle);
        
        String data = "ANGLE:" + String(angle) + "=" + String((int)distance) + "cm";
        movementChar->setValue(data.c_str());
        movementChar->notify();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.printf("📐 Angle %d° = %.1f cm\n", angle, distance);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd == "LIDAR_DEBUG_ON" || cmd == "lidar_debug_on") {
        lidar.enableDebugPrint(true);
        
        #if DEBUG_MODE
        Serial.println("✅ LiDAR continuous debug printing enabled");
        #endif
    }
    else if (cmd == "LIDAR_DEBUG_OFF" || cmd == "lidar_debug_off") {
        lidar.enableDebugPrint(false);
        
        #if DEBUG_MODE
        Serial.println("🔇 LiDAR continuous debug printing disabled");
        #endif
    }
    else if (cmd == "LIDAR_TEST" || cmd == "lidar_test") {
        // فحص شامل - كل 45 درجة
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("📊 LiDAR Full Test - Every 45°:");
        Serial.println("───────────────────────────────────────");
        
        for(int angle = 0; angle < 360; angle += 45) {
            float dist = lidar.getDistanceAtAngle(angle);
            String direction = "";
            
            if(angle == 0) direction = "Front";
            else if(angle == 45) direction = "Front-Right";
            else if(angle == 90) direction = "Right";
            else if(angle == 135) direction = "Back-Right (Blind)";
            else if(angle == 180) direction = "Back (Blind)";
            else if(angle == 225) direction = "Back-Left (Blind)";
            else if(angle == 270) direction = "Left";
            else if(angle == 315) direction = "Front-Left";
            
            Serial.printf("  %3d° [%-18s]: %6.1f cm\n", angle, direction.c_str(), dist);
        }
        
        Serial.println("───────────────────────────────────────");
        Serial.printf("📏 Range: %.1f - %.1f cm\n", lidar.getMinDistance(), lidar.getMaxDistance());
        Serial.printf("📊 Points/sec: %d\n", lidar.getPointCount());
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd == "SLAM_START" || cmd == "slam_start") {
        lidar.startStreaming();
        
        #if DEBUG_MODE
        Serial.println("✅ SLAM Streaming started");
        #endif
    }
    else if (cmd == "SLAM_STOP" || cmd == "slam_stop") {
        lidar.stopStreaming();
        
        #if DEBUG_MODE
        Serial.println("⛔ SLAM Streaming stopped");
        #endif
    }
    else if (cmd == "SLAM_DATA" || cmd == "slam_data") {
        // إرسال جميع نقاط المسح للـ SLAM
        String scanData = lidar.getAllScanPoints();
        
        // إرسال البيانات للتطبيق
        movementChar->setValue(scanData.c_str());
        movementChar->notify();
        
        #if DEBUG_MODE
        Serial.println("📡 SLAM scan data sent");
        #endif
    }
    
    // ============ أوامر Odometry ============
    else if (cmd == "ODOM_RESET" || cmd == "odom_reset") {
        odometry.reset();
        lidar.resetPose();
        
        #if DEBUG_MODE
        Serial.println("🔄 Odometry reset to origin");
        #endif
    }
    else if (cmd == "ODOM_INFO" || cmd == "odom_info") {
        String info = odometry.getDebugInfo();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("📐 Odometry Info:");
        Serial.println(info);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd == "ODOM_POSE" || cmd == "odom_pose") {
        float x, y, angle;
        odometry.getPose(x, y, angle);
        
        String data = "POSE:X=" + String(x, 1) + 
                     ",Y=" + String(y, 1) + 
                     ",A=" + String(angle, 1);
        
        movementChar->setValue(data.c_str());
        movementChar->notify();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.printf("📍 Robot Pose: X=%.1f cm, Y=%.1f cm, θ=%.1f°\n", x, y, angle);
        Serial.printf("📊 Total Distance: %.1f cm\n", odometry.getTotalDistance());
        Serial.printf("🔄 Total Rotation: %.1f°\n", odometry.getTotalRotation());
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    else if (cmd.startsWith("ODOM_SET:")) {
        // مثال: ODOM_SET:100,200,90 (x=100, y=200, angle=90)
        String params = cmd.substring(9);
        int comma1 = params.indexOf(',');
        int comma2 = params.indexOf(',', comma1 + 1);
        
        if (comma1 > 0 && comma2 > 0) {
            float x = params.substring(0, comma1).toFloat();
            float y = params.substring(comma1 + 1, comma2).toFloat();
            float angle = params.substring(comma2 + 1).toFloat();
            
            odometry.setPose(x, y, angle);
            lidar.setPose(x, y, angle);
            
            #if DEBUG_MODE
            Serial.printf("📍 Odometry pose set to: (%.1f, %.1f, %.1f°)\n", x, y, angle);
            #endif
        }
    }
    
    // ============ أوامر شريط LED ============
    else if (cmd == "LED_ON" || cmd == "led_on") {
        ledStrip.turnOn();
        
        #if DEBUG_MODE
        Serial.println("💡 LED Strip turned ON");
        #endif
    }
    else if (cmd == "LED_OFF" || cmd == "led_off") {
        ledStrip.turnOff();
        
        #if DEBUG_MODE
        Serial.println("💡 LED Strip turned OFF");
        #endif
    }
    else if (cmd == "LED_TOGGLE" || cmd == "led_toggle") {
        ledStrip.toggle();
        
        #if DEBUG_MODE
        Serial.printf("💡 LED Strip toggled: %s\n", ledStrip.isEnabled() ? "ON" : "OFF");
        #endif
    }
    else if (cmd.startsWith("LED_BRIGHTNESS:")) {
        // مثال: LED_BRIGHTNESS:100
        int brightness = cmd.substring(15).toInt();
        ledStrip.setBrightness(brightness);
        
        #if DEBUG_MODE
        Serial.printf("💡 LED Brightness: %d\n", brightness);
        #endif
    }
    else if (cmd.startsWith("LED_COLOR:")) {
        // مثال: LED_COLOR:255,0,0 (أحمر)
        String params = cmd.substring(10);
        int comma1 = params.indexOf(',');
        int comma2 = params.indexOf(',', comma1 + 1);
        
        if (comma1 > 0 && comma2 > 0) {
            uint8_t r = params.substring(0, comma1).toInt();
            uint8_t g = params.substring(comma1 + 1, comma2).toInt();
            uint8_t b = params.substring(comma2 + 1).toInt();
            
            ledStrip.setModeSolid(r, g, b);
            
            #if DEBUG_MODE
            Serial.printf("💡 LED Color: R:%d G:%d B:%d\n", r, g, b);
            #endif
        }
    }
    else if (cmd == "LED_RAINBOW" || cmd == "led_rainbow") {
        ledStrip.setModeRainbow();
        
        #if DEBUG_MODE
        Serial.println("💡 LED Mode: Rainbow");
        #endif
    }
    else if (cmd == "LED_FADE" || cmd == "led_fade") {
        ledStrip.setModeFade();
        
        #if DEBUG_MODE
        Serial.println("💡 LED Mode: Fade");
        #endif
    }
    else if (cmd == "LED_RANDOM" || cmd == "led_random") {
        ledStrip.setModeRandom();
        
        #if DEBUG_MODE
        Serial.println("💡 LED Mode: Random");
        #endif
    }
    else if (cmd.startsWith("LED_WIPE:")) {
        // مثال: LED_WIPE:0,255,0 (أخضر)
        String params = cmd.substring(9);
        int comma1 = params.indexOf(',');
        int comma2 = params.indexOf(',', comma1 + 1);
        
        if (comma1 > 0 && comma2 > 0) {
            uint8_t r = params.substring(0, comma1).toInt();
            uint8_t g = params.substring(comma1 + 1, comma2).toInt();
            uint8_t b = params.substring(comma2 + 1).toInt();
            
            ledStrip.setModeWipe(r, g, b);
            
            #if DEBUG_MODE
            Serial.printf("💡 LED Mode: Wipe (R:%d G:%d B:%d)\n", r, g, b);
            #endif
        }
    }
    // Quick color presets
    else if (cmd == "LED_RED" || cmd == "led_red") {
        ledStrip.setRed();
        #if DEBUG_MODE
        Serial.println("💡 LED: Red");
        #endif
    }
    else if (cmd == "LED_GREEN" || cmd == "led_green") {
        ledStrip.setGreen();
        #if DEBUG_MODE
        Serial.println("💡 LED: Green");
        #endif
    }
    else if (cmd == "LED_BLUE" || cmd == "led_blue") {
        ledStrip.setBlue();
        #if DEBUG_MODE
        Serial.println("💡 LED: Blue");
        #endif
    }
    else if (cmd == "LED_WHITE" || cmd == "led_white") {
        ledStrip.setWhite();
        #if DEBUG_MODE
        Serial.println("💡 LED: White");
        #endif
    }
    else if (cmd == "LED_YELLOW" || cmd == "led_yellow") {
        ledStrip.setYellow();
        #if DEBUG_MODE
        Serial.println("💡 LED: Yellow");
        #endif
    }
    else if (cmd == "LED_CYAN" || cmd == "led_cyan") {
        ledStrip.setCyan();
        #if DEBUG_MODE
        Serial.println("💡 LED: Cyan");
        #endif
    }
    else if (cmd == "LED_MAGENTA" || cmd == "led_magenta") {
        ledStrip.setMagenta();
        #if DEBUG_MODE
        Serial.println("💡 LED: Magenta");
        #endif
    }
    else if (cmd == "LED_ORANGE" || cmd == "led_orange") {
        ledStrip.setOrange();
        #if DEBUG_MODE
        Serial.println("💡 LED: Orange");
        #endif
    }
    else if (cmd == "LED_PURPLE" || cmd == "led_purple") {
        ledStrip.setPurple();
        #if DEBUG_MODE
        Serial.println("💡 LED: Purple");
        #endif
    }
    else if (cmd == "LED_STATUS" || cmd == "led_status") {
        String status = "LED:";
        status += ledStrip.isEnabled() ? "ON" : "OFF";
        status += ",MODE:" + ledStrip.getModeName();
        status += ",BRIGHTNESS:" + String(ledStrip.getBrightness());
        
        movementChar->setValue(status.c_str());
        movementChar->notify();
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("💡 LED Strip Status:");
        Serial.printf("   State: %s\n", ledStrip.isEnabled() ? "ON" : "OFF");
        Serial.printf("   Mode: %s\n", ledStrip.getModeName().c_str());
        Serial.printf("   Brightness: %d\n", ledStrip.getBrightness());
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    // ============ أوامر الفولت والبطارية ============
    else if (cmd == "GET_VOLTAGE" || cmd == "get_voltage") {
        float voltage = batterySensor.getFilteredVoltage();
        int percentage = batterySensor.getBatteryPercentage();
        
        String data = "VOLTAGE:" + String(voltage, 2);
        movementChar->setValue(data.c_str());
        movementChar->notify();
        
        #if DEBUG_MODE
        Serial.printf("⚡ Battery: %.2fV (%d%%)\n", voltage, percentage);
        #endif
    }
    
    // ============ أوامر الريلاي ============
    else if (cmd == "RELAY_ON" || cmd == "relay_on") {
        digitalWrite(RELAY_1_PIN, HIGH);
        
        #if DEBUG_MODE
        Serial.println("⚡ Relay ON");
        #endif
    }
    else if (cmd == "RELAY_OFF" || cmd == "relay_off") {
        digitalWrite(RELAY_1_PIN, LOW);
        
        #if DEBUG_MODE
        Serial.println("⚡ Relay OFF");
        #endif
    }
    else if (cmd.startsWith("RELAY_TIMER:")) {
        // مثال: RELAY_TIMER:10 (10 ثواني)
        int seconds = cmd.substring(12).toInt();
        if (seconds < 1) seconds = 1;
        if (seconds > 3600) seconds = 3600;  // حد أقصى ساعة
        
        digitalWrite(RELAY_1_PIN, HIGH);
        
        #if DEBUG_MODE
        Serial.printf("⏱️ Relay ON for %d seconds\n", seconds);
        #endif
        
        // إنشاء تاسك للإيقاف التلقائي
        // ملاحظة: هذا يستخدم delay - يمكن تحسينه باستخدام millis() أو FreeRTOS
        delay(seconds * 1000);
        digitalWrite(RELAY_1_PIN, LOW);
        
        #if DEBUG_MODE
        Serial.println("⏱️ Relay Timer finished - OFF");
        #endif
    }
    
    // ============ أوامر الجرس (Buzzer) ============
    else if (cmd == "BUZZER_ON" || cmd == "buzzer_on") {
        ledcWrite(PWM_CHANNEL_BUZZER, buzzerVolume);
        
        #if DEBUG_MODE
        Serial.printf("🔔 Buzzer turned ON (volume: %d)\n", buzzerVolume);
        #endif
    }
    else if (cmd == "BUZZER_OFF" || cmd == "buzzer_off") {
        ledcWrite(PWM_CHANNEL_BUZZER, 0);
        
        #if DEBUG_MODE
        Serial.println("🔔 Buzzer turned OFF");
        #endif
    }
    else if (cmd == "BUZZER_BEEP" || cmd == "buzzer_beep") {
        // صفارة قصيرة (200ms)
        ledcWrite(PWM_CHANNEL_BUZZER, buzzerVolume);
        delay(200);
        ledcWrite(PWM_CHANNEL_BUZZER, 0);
        
        #if DEBUG_MODE
        Serial.println("🔔 Buzzer beep (200ms)");
        #endif
    }
    else if (cmd.startsWith("BUZZER_BEEP:")) {
        // مثال: BUZZER_BEEP:500 (صفارة 500ms)
        int durationMs = cmd.substring(12).toInt();
        if (durationMs < 50) durationMs = 50;
        if (durationMs > 5000) durationMs = 5000;  // حد أقصى 5 ثواني
        
        ledcWrite(PWM_CHANNEL_BUZZER, buzzerVolume);
        delay(durationMs);
        ledcWrite(PWM_CHANNEL_BUZZER, 0);
        
        #if DEBUG_MODE
        Serial.printf("🔔 Buzzer beep (%dms)\n", durationMs);
        #endif
    }
    else if (cmd.startsWith("BUZZER_PATTERN:")) {
        // مثال: BUZZER_PATTERN:3 (3 صفارات قصيرة)
        int count = cmd.substring(15).toInt();
        if (count < 1) count = 1;
        if (count > 10) count = 10;  // حد أقصى 10 صفارات
        
        #if DEBUG_MODE
        Serial.printf("🔔 Buzzer pattern: %d beeps\n", count);
        #endif
        
        for (int i = 0; i < count; i++) {
            ledcWrite(PWM_CHANNEL_BUZZER, buzzerVolume);
            delay(150);
            ledcWrite(PWM_CHANNEL_BUZZER, 0);
            if (i < count - 1) delay(150);  // توقف بين الصفارات
        }
    }
    else if (cmd.startsWith("BUZZER_VOLUME:")) {
        // مثال: BUZZER_VOLUME:200 (مستوى الصوت 0-255)
        int volume = cmd.substring(14).toInt();
        if (volume < 0) volume = 0;
        if (volume > 255) volume = 255;
        
        buzzerVolume = volume;
        
        #if DEBUG_MODE
        Serial.printf("🔔 Buzzer volume set to: %d\n", buzzerVolume);
        #endif
    }
    else if (cmd == "GET_BUZZER_VOLUME" || cmd == "get_buzzer_volume") {
        // إرسال مستوى الصوت الحالي
        String volumeMsg = "BUZZER_VOLUME:" + String(buzzerVolume);
        bluetooth.sendMovementData(volumeMsg);
        
        #if DEBUG_MODE
        Serial.printf("🔔 Current buzzer volume: %d\n", buzzerVolume);
        #endif
    }
}

