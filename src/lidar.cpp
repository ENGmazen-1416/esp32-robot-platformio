#include "lidar.h"
#include "config.h"

// ================================================================================================
// 📡 LIDAR MANAGER IMPLEMENTATION
// ================================================================================================

// Static instance pointer
LidarManager* LidarManager::instance = nullptr;

LidarManager::LidarManager() {
    lidarSerial = nullptr;
    rplidar = nullptr;
    motorPin = 0;
    motorSpeed = 255;
    isScanning = false;
    lastUpdateTime = 0;
    pointCount = 0;
    minDistance = 9999.0;
    maxDistance = 0.0;
    debugPrintEnabled = true;  // مفعّل افتراضياً
    streamingEnabled = false;
    lidarTaskHandle = nullptr;
    
    // LD19 initialization
    detectedType = LIDAR_TYPE_UNKNOWN;
    typeDetected = false;
    ld19BufferIndex = 0;
    ld19LastAngle = 0;
    memset(ld19Buffer, 0, LD19_BUFFER_SIZE);
    
    frontMinDist = 9999.0;
    backMinDist = 9999.0;
    leftMinDist = 9999.0;
    rightMinDist = 9999.0;
    
    // Clear scan data
    for(int i = 0; i < MAX_POINTS; i++) {
        scanData[i].angle = i;
        scanData[i].distance = 0;
        scanData[i].quality = 0;
        scanData[i].valid = false;
    }
    
    instance = this;
}

LidarManager::~LidarManager() {
    if(isScanning) {
        stopScan();
    }
    stopMotor();
    
    if(rplidar) {
        delete rplidar;
    }
}

// ✅ Task للـ LiDAR - يعمل على Core 1 منفصل!
void LidarManager::lidarTask(void* param) {
    LidarManager* lidar = (LidarManager*)param;
    
    #if DEBUG_MODE
    Serial.printf("✅ LiDAR Task started on Core %d (Type: %s)\n", 
                  xPortGetCoreID(), lidar->getLidarTypeName().c_str());
    #endif
    
    while(true) {
        if(lidar->isScanning && lidar->lidarSerial) {
            
            // ========== LD19/NMOD2 Mode ==========
            if(lidar->detectedType == LIDAR_TYPE_LD19) {
                // Read available data into buffer
                while(lidar->lidarSerial->available() && 
                      lidar->ld19BufferIndex < LD19_BUFFER_SIZE - 50) {
                    lidar->ld19Buffer[lidar->ld19BufferIndex++] = lidar->lidarSerial->read();
                }
                
                // Parse all available packets
                while(lidar->parseLD19Packet()) {
                    // processLD19Data is called inside parseLD19Packet
                }
            }
            // ========== RPLiDAR Mode ==========
            else if(lidar->detectedType == LIDAR_TYPE_RPLIDAR && lidar->rplidar) {
                // Handle incoming data - 1 time per loop (أولوية للمحركات!)
                for(int i = 0; i < 1; i++) {
                    int8_t result = lidar->rplidar->handleData(false, false);
                    
                    if(result < 0) {
                        #if DEBUG_MODE
                        static unsigned long lastErrorPrint = 0;
                        if(millis() - lastErrorPrint > 5000) {
                            Serial.println("❌ LiDAR data error");
                            lastErrorPrint = millis();
                        }
                        #endif
                        break;
                    }
                }
            }
        }
        
        // أعط وقت أطول لمهام أخرى (Hall Sensors ISR أولوية!)
        vTaskDelay(5);  // 5ms delay ✅
    }
}

void LidarManager::begin(int rx, int tx, int motorPwmPin) {
    motorPin = motorPwmPin;
    
    // Setup motor PWM (using old API for compatibility)
    // Note: LD19 doesn't need this, but we set it up anyway
    ledcSetup(PWM_CHANNEL_LIDAR, 25000, 8);  // 25kHz, 8-bit
    ledcAttachPin(motorPin, PWM_CHANNEL_LIDAR);
    ledcWrite(PWM_CHANNEL_LIDAR, 0);
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    Serial.println("🔍 LiDAR Auto-Detection Starting...");
    Serial.printf("   Motor Pin: GPIO%d\n", motorPin);
    Serial.printf("   RX: GPIO%d, TX: GPIO%d\n", rx, tx);
    Serial.println("═══════════════════════════════════════");
    #endif
    
    // Setup Serial2 for LiDAR
    lidarSerial = new HardwareSerial(2);
    lidarSerial->setRxBufferSize(1024);  // Larger buffer for LD19
    
    // ========== Try LD19 First (230400 baud) ==========
    #if DEBUG_MODE
    Serial.println("📡 Trying LD19/NMOD2 @ 230400 baud...");
    #endif
    
    lidarSerial->begin(LD19_BAUD_RATE, SERIAL_8N1, rx, tx);
    delay(500);  // Wait for serial to stabilize
    
    // Clear any garbage data
    while(lidarSerial->available()) {
        lidarSerial->read();
    }
    
    // Wait and check for LD19 header (55 AA 07 0C)
    unsigned long startTime = millis();
    bool ld19Found = false;
    int bytesRead = 0;
    
    while(millis() - startTime < 2000 && !ld19Found) {  // 2 second timeout
        if(lidarSerial->available()) {
            uint8_t b = lidarSerial->read();
            ld19Buffer[bytesRead % LD19_BUFFER_SIZE] = b;
            bytesRead++;
            
            // Check for LD19 header pattern: 55 AA 07 0C
            if(bytesRead >= 4) {
                int idx = (bytesRead - 4) % LD19_BUFFER_SIZE;
                if(ld19Buffer[idx] == 0x55 && 
                   ld19Buffer[(idx+1) % LD19_BUFFER_SIZE] == 0xAA &&
                   ld19Buffer[(idx+2) % LD19_BUFFER_SIZE] == 0x07 &&
                   ld19Buffer[(idx+3) % LD19_BUFFER_SIZE] == 0x0C) {
                    ld19Found = true;
                }
            }
        }
        delay(1);
    }
    
    if(ld19Found) {
        // LD19 detected!
        detectedType = LIDAR_TYPE_LD19;
        typeDetected = true;
        ld19BufferIndex = 0;
        memset(ld19Buffer, 0, LD19_BUFFER_SIZE);
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("✅ LD19/NMOD2 LiDAR DETECTED!");
        Serial.println("   Protocol: 55 AA 07 0C");
        Serial.println("   Baud Rate: 230400");
        Serial.println("   Motor: Auto (no PWM needed)");
        Serial.println("═══════════════════════════════════════");
        #endif
        
        return;  // Done - LD19 ready
    }
    
    // ========== LD19 not found, try RPLiDAR (115200 baud) ==========
    #if DEBUG_MODE
    Serial.println("❌ LD19 not found. Trying RPLiDAR @ 115200 baud...");
    #endif
    
    lidarSerial->end();
    delay(100);
    
    // Create RPlidar object with 115200 baud
    rplidar = new RPlidar(*lidarSerial);
    rplidar->init(rx, tx);  // This uses 115200 internally
    
    // Set callback
    rplidar->postParseCallback = dataCallback;
    
    // Check connection
    if(!rplidar->connectionCheck()) {
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("❌ No LiDAR detected!");
        Serial.println("   Check wiring and power supply");
        Serial.println("═══════════════════════════════════════");
        #endif
        detectedType = LIDAR_TYPE_UNKNOWN;
    } else {
        detectedType = LIDAR_TYPE_RPLIDAR;
        typeDetected = true;
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("✅ RPLiDAR A1 DETECTED!");
        Serial.println("   Protocol: A5 5A");
        Serial.println("   Baud Rate: 115200");
        Serial.printf("   Motor PWM: GPIO%d\n", motorPin);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
}

void LidarManager::startMotor() {
    // LD19 has auto-running motor, no PWM needed
    if(detectedType == LIDAR_TYPE_LD19) {
        #if DEBUG_MODE
        Serial.println("ℹ️ LD19 motor is auto-running (no PWM control)");
        #endif
        return;
    }
    
    ledcWrite(PWM_CHANNEL_LIDAR, motorSpeed);
    
    #if DEBUG_MODE
    Serial.printf("✅ LiDAR motor started - speed: %d\n", motorSpeed);
    #endif
}

void LidarManager::stopMotor() {
    // LD19 has auto-running motor, no PWM needed
    if(detectedType == LIDAR_TYPE_LD19) {
        #if DEBUG_MODE
        Serial.println("ℹ️ LD19 motor is auto-running (no PWM control)");
        #endif
        return;
    }
    
    ledcWrite(PWM_CHANNEL_LIDAR, 0);
    
    #if DEBUG_MODE
    Serial.println("⛔ LiDAR motor stopped");
    #endif
}

void LidarManager::setMotorSpeed(int speed) {
    // LD19 has auto-running motor, no PWM needed
    if(detectedType == LIDAR_TYPE_LD19) {
        return;
    }
    
    motorSpeed = constrain(speed, 50, 255);
    if(isScanning) {
        ledcWrite(PWM_CHANNEL_LIDAR, motorSpeed);
    }
}

bool LidarManager::startScan() {
    // Check if lidar was detected
    if(detectedType == LIDAR_TYPE_UNKNOWN) {
        #if DEBUG_MODE
        Serial.println("❌ Cannot start scan - no LiDAR detected!");
        #endif
        return false;
    }
    
    bool success = false;
    
    // ========== LD19 Mode ==========
    if(detectedType == LIDAR_TYPE_LD19) {
        // LD19 is always scanning when powered, just start reading
        ld19BufferIndex = 0;
        memset(ld19Buffer, 0, LD19_BUFFER_SIZE);
        ld19LastAngle = 0;
        success = true;
        
        #if DEBUG_MODE
        Serial.println("✅ LD19 scan ready (motor auto-running)");
        #endif
    }
    // ========== RPLiDAR Mode ==========
    else if(detectedType == LIDAR_TYPE_RPLIDAR && rplidar) {
        // Start motor first
        startMotor();
        delay(1000);  // Wait for motor to stabilize
        
        // Start express scan (boost mode)
        success = rplidar->startExpressScan(EXPRESS_SCAN_WORKING_MODE_BOOST);
        
        if(!success) {
            stopMotor();
            #if DEBUG_MODE
            Serial.println("❌ RPLiDAR scan start failed");
            #endif
            return false;
        }
    }
    
    if(success) {
        isScanning = true;
        pointCount = 0;
        minDistance = 9999.0;
        maxDistance = 0.0;
        lastUpdateTime = millis();
        
        // مسح البيانات القديمة
        for(int i = 0; i < MAX_POINTS; i++) {
            scanData[i].valid = false;
            scanData[i].distance = 0;
        }
        
        // ✅ إنشاء Task على Core 1 (منفصل تماماً!)
        if(lidarTaskHandle == nullptr) {
            xTaskCreatePinnedToCore(
                lidarTask,          // الـ function
                "LidarTask",        // اسم الـ task
                8192,               // حجم Stack (8KB) ✅ زيادة لمنع Stack Overflow!
                this,               // معامل (pointer للـ object)
                1,                  // أولوية منخفضة (المحركات أهم!)
                &lidarTaskHandle,   // handle للتحكم
                1                   // ✅ Core 1 (منفصل!)
            );
        }
        
        #if DEBUG_MODE
        Serial.printf("✅ LiDAR scanning started (%s)\n", getLidarTypeName().c_str());
        if(debugPrintEnabled) {
            Serial.println("📊 Continuous debug printing: ON");
        } else {
            Serial.println("🔇 Continuous debug printing: OFF");
        }
        #endif
    }
    
    return success;
}

void LidarManager::stopScan() {
    if(!isScanning) {
        return;
    }
    
    // ========== LD19 Mode ==========
    if(detectedType == LIDAR_TYPE_LD19) {
        isScanning = false;
        ld19BufferIndex = 0;
        // LD19 motor keeps running - that's OK
    }
    // ========== RPLiDAR Mode ==========
    else if(detectedType == LIDAR_TYPE_RPLIDAR && rplidar) {
        rplidar->stopScan();
        isScanning = false;
        stopMotor();
    }
    
    // ✅ إيقاف وحذف الـ Task
    if(lidarTaskHandle != nullptr) {
        vTaskDelete(lidarTaskHandle);
        lidarTaskHandle = nullptr;
    }
    
    #if DEBUG_MODE
    Serial.printf("⛔ LiDAR scanning stopped (%s)\n", getLidarTypeName().c_str());
    Serial.println("⛔ LiDAR Task terminated");
    #endif
}

void LidarManager::update() {
    // ✅ لا حاجة لهذه الدالة - الـ Task على Core 1 يتولى المهمة!
    // تُترك فارغة للتوافق مع الكود القديم
    return;
}

void LidarManager::dataCallback(RPlidar* lidar, uint16_t dist, uint16_t angle_q6, uint8_t newRotFlag, int8_t quality) {
    if(instance) {
        instance->processDataPoint(dist, angle_q6, newRotFlag, quality);
    }
}

void LidarManager::processDataPoint(uint16_t dist, uint16_t angle_q6, uint8_t newRotFlag, int8_t quality) {
    // Express mode يعطي المسافة بـ mm مباشرة
    float distance = dist / 10.0;  // mm to cm
    float angle = angle_q6 / 64.0;  // q6 format: angle_q6 >> 6 = angle_q6 / 64
    
    // Ignore invalid data (RPLidar A1/A2 max range: 12m = 1200cm)
    if(distance <= 0 || distance > 1200) {
        return;  // تجاهل البيانات غير الصحيحة
    }
    
    pointCount++;
    
    // Update min and max distance
    if(distance > 0) {
        if(distance < minDistance) {
            minDistance = distance;
        }
        if(distance > maxDistance) {
            maxDistance = distance;
        }
    }
    
    // Store in array (round angle to nearest degree)
    int angleIndex = (int)(angle + 0.5) % 360;
    
    scanData[angleIndex].angle = angle;
    scanData[angleIndex].distance = distance;
    scanData[angleIndex].quality = quality;
    scanData[angleIndex].valid = true;
    
    // Print every 0.2 seconds (200ms) for real-time monitoring
    if(debugPrintEnabled && (millis() - lastUpdateTime >= 200)) {
        updateZoneDistances();
        
        // عد النقاط الصحيحة في المصفوفة
        int validCount = 0;
        int zone1 = 0;  // 0-90°
        int zone2 = 0;  // 90-180°
        int zone3 = 0;  // 180-270°
        int zone4 = 0;  // 270-360°
        
        for(int i = 0; i < MAX_POINTS; i++) {
            if(scanData[i].valid && scanData[i].distance > 0) {
                validCount++;
                
                // توزيع حسب الزوايا
                if(i < 90) zone1++;
                else if(i < 180) zone2++;
                else if(i < 270) zone3++;
                else zone4++;
            }
        }
        
        Serial.printf("📊 LiDAR: Points=%d, Valid=%d | Front=%.0fcm | Right=%.0fcm | Back=%.0fcm | Left=%.0fcm | Range: %.0f-%.0fcm\n", 
                     pointCount, validCount, frontMinDist, rightMinDist, backMinDist, leftMinDist, minDistance, maxDistance);
        Serial.printf("🔍 Zones: 0-90°=%d | 90-180°=%d | 180-270°=%d | 270-360°=%d\n", 
                     zone1, zone2, zone3, zone4);
        
        lastUpdateTime = millis();
        pointCount = 0;
        minDistance = 9999.0;
        maxDistance = 0.0;
    }
    
    // Update zone distances every rotation
    if(newRotFlag) {
        updateZoneDistances();
    }
}

void LidarManager::updateZoneDistances() {
    frontMinDist = 9999.0;
    backMinDist = 9999.0;
    leftMinDist = 9999.0;
    rightMinDist = 9999.0;
    
    int frontCount = 0, rightCount = 0, leftCount = 0;
    
    // Front: 315-45° (0° ± 45°)
    for(int i = 315; i < 360; i++) {
        if(scanData[i].valid && scanData[i].distance > 0 && scanData[i].distance < 1200) {
            if(scanData[i].distance < frontMinDist) {
                frontMinDist = scanData[i].distance;
            }
            frontCount++;
        }
    }
    for(int i = 0; i <= 45; i++) {
        if(scanData[i].valid && scanData[i].distance > 0 && scanData[i].distance < 1200) {
            if(scanData[i].distance < frontMinDist) {
                frontMinDist = scanData[i].distance;
            }
            frontCount++;
        }
    }
    
    // Right: 45-135° (90° ± 45°)
    for(int i = 45; i <= 135; i++) {
        if(scanData[i].valid && scanData[i].distance > 0 && scanData[i].distance < 1200) {
            if(scanData[i].distance < rightMinDist) {
                rightMinDist = scanData[i].distance;
            }
            rightCount++;
        }
    }
    
    // Back: 135-225° (180° ± 45°) - ✅ تم تفعيل الكشف الخلفي
    int backCount = 0;
    for(int i = 135; i <= 225; i++) {
        if(scanData[i].valid && scanData[i].distance > 0 && scanData[i].distance < 1200) {
            if(scanData[i].distance < backMinDist) {
                backMinDist = scanData[i].distance;
            }
            backCount++;
        }
    }
    
    // Left: 225-315° (270° ± 45°)
    for(int i = 225; i <= 315; i++) {
        if(scanData[i].valid && scanData[i].distance > 0 && scanData[i].distance < 1200) {
            if(scanData[i].distance < leftMinDist) {
                leftMinDist = scanData[i].distance;
            }
            leftCount++;
        }
    }
    
    // إذا لم تكن هناك نقاط valid، اجعلها 0 بدلاً من 9999
    if(frontCount == 0) frontMinDist = 0;
    if(rightCount == 0) rightMinDist = 0;
    if(backCount == 0) backMinDist = 0;
    if(leftCount == 0) leftMinDist = 0;
}

bool LidarManager::isActive() {
    return isScanning;
}

int LidarManager::getPointCount() {
    return pointCount;
}

float LidarManager::getMinDistance() {
    return minDistance;
}

float LidarManager::getMaxDistance() {
    return maxDistance;
}

float LidarManager::getFrontDistance() {
    return frontMinDist;
}

float LidarManager::getBackDistance() {
    return backMinDist;
}

float LidarManager::getLeftDistance() {
    return leftMinDist;
}

float LidarManager::getRightDistance() {
    return rightMinDist;
}

float LidarManager::getDistanceAtAngle(int angle) {
    angle = angle % 360;
    if(angle < 0) angle += 360;
    
    if(scanData[angle].valid) {
        return scanData[angle].distance;
    }
    return 0;
}

void LidarManager::enableDebugPrint(bool enable) {
    debugPrintEnabled = enable;
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    if(enable) {
        Serial.println("✅ LiDAR Debug Print ENABLED");
    } else {
        Serial.println("🔇 LiDAR Debug Print DISABLED");
    }
    Serial.println("═══════════════════════════════════════");
    #endif
}

bool LidarManager::isDebugPrintEnabled() {
    return debugPrintEnabled;
}

String LidarManager::getStatus() {
    String status = "LiDAR: ";
    status += isScanning ? "ACTIVE" : "STOPPED";
    status += " | Front: " + String((int)frontMinDist) + "cm";
    status += " | Right: " + String((int)rightMinDist) + "cm";
    status += " | Back: " + String((int)backMinDist) + "cm";
    status += " | Left: " + String((int)leftMinDist) + "cm";
    return status;
}

// ================================================================================================
// 📡 SLAM DATA STREAMING
// ================================================================================================

void LidarManager::startStreaming() {
    streamingEnabled = true;
    
    #if DEBUG_MODE
    Serial.println("✅ LiDAR SLAM Streaming STARTED");
    #endif
}

void LidarManager::stopStreaming() {
    streamingEnabled = false;
    
    #if DEBUG_MODE
    Serial.println("⛔ LiDAR SLAM Streaming STOPPED");
    #endif
}

bool LidarManager::isStreaming() {
    return streamingEnabled;
}

String LidarManager::getAllScanPoints() {
    if(!isScanning) {
        return "SLAM:ERROR";
    }
    
    // تنسيق جديد: "SLAM:x,y,angle|angle1,dist1;angle2,dist2;...;angleN,distN"
    String data = "SLAM:";
    
    // 1️⃣ إضافة موقع الروبوت (Pose) - ✅ مع تنعيم وتطبيع الزاوية
    
    // ⚡ Static variables for pose smoothing
    static float smoothX = 0;
    static float smoothY = 0;
    static float smoothAngle = 0;
    static bool firstPose = true;
    
    float normalizedAngle = currentPose.angle;
    while (normalizedAngle >= 360.0) normalizedAngle -= 360.0;
    while (normalizedAngle < 0.0) normalizedAngle += 360.0;
    
    // Apply smoothing (alpha = 0.3 for stability)
    const float POSE_SMOOTH_ALPHA = 0.3;
    if(firstPose) {
        smoothX = currentPose.x;
        smoothY = currentPose.y;
        smoothAngle = normalizedAngle;
        firstPose = false;
    } else {
        smoothX = POSE_SMOOTH_ALPHA * currentPose.x + (1.0 - POSE_SMOOTH_ALPHA) * smoothX;
        smoothY = POSE_SMOOTH_ALPHA * currentPose.y + (1.0 - POSE_SMOOTH_ALPHA) * smoothY;
        
        // Special handling for angle wrap-around
        float angleDiff = normalizedAngle - smoothAngle;
        if(angleDiff > 180.0) angleDiff -= 360.0;
        if(angleDiff < -180.0) angleDiff += 360.0;
        smoothAngle += POSE_SMOOTH_ALPHA * angleDiff;
        
        // Re-normalize
        while (smoothAngle >= 360.0) smoothAngle -= 360.0;
        while (smoothAngle < 0.0) smoothAngle += 360.0;
    }
    
    // Round to reduce jitter (0.5cm precision)
    float sendX = round(smoothX * 2) / 2.0;
    float sendY = round(smoothY * 2) / 2.0;
    float sendAngle = round(smoothAngle);
    
    data += String(sendX, 1);  // x position
    data += ",";
    data += String(sendY, 1);  // y position
    data += ",";
    data += String(sendAngle, 0);  // ✅ زاوية مطبّعة بدون كسور
    data += "|";  // فاصل بين الموقع والنقاط
    
    // 2️⃣ إضافة نقاط الليدار - مرتبة بالزاوية مثل RPLiDAR
    int validPoints = 0;
    
    // ✅ إرسال نقاط مرتبة: 0°, 6°, 12°, 18°, ... , 354° (60 نقطة)
    // نبدأ من 0° ونتقدم بـ 6 درجات للحصول على 60 نقطة مرتبة
    for(int angle = 0; angle < 360; angle += 6) {
        // ⚠️ Skip blind zone (135° - 225°) - robot body
        if(angle >= 135 && angle <= 225) {
            continue;
        }
        
        // استخدم الزاوية كـ index مباشرة (scanData مفهرس بالزاوية)
        int idx = angle % 360;
        
        // Only send valid points within reasonable range
        if(scanData[idx].valid && scanData[idx].distance > 10 && scanData[idx].distance < 500) {
            if(validPoints > 0) {
                data += ";";
            }
            // تنسيق مختصر: angle,dist - نستخدم الزاوية من الـ index وليس من البيانات
            data += String(angle);  // ✅ زاوية مرتبة
            data += ",";
            data += String((int)scanData[idx].distance);
            validPoints++;
            
            // حد أقصى 50 نقطة أو 400 بايت
            if(validPoints >= 50 || data.length() > 400) {
                break;
            }
        }
    }
    
    if(validPoints == 0) {
        return "SLAM:NODATA";
    }
    
    #if DEBUG_MODE
    static unsigned long lastSlamPrint = 0;
    if (millis() - lastSlamPrint > 2000) {  // كل ثانيتين
        Serial.printf("📡 SLAM: %d chars, %d pts | Pose: X=%.1f Y=%.1f θ=%.1f°\n", 
                      data.length(), validPoints, currentPose.x, currentPose.y, normalizedAngle);
        lastSlamPrint = millis();
    }
    #endif
    
    return data;
}

// ================================================================================================
// 🤖 ROBOT POSE MANAGEMENT
// ================================================================================================

/**
 * تحديث موقع الروبوت (نسبي)
 * deltaX, deltaY: بالـ cm
 * deltaAngle: بالدرجات
 */
void LidarManager::updatePose(float deltaX, float deltaY, float deltaAngle) {
    // تحديث الزاوية أولاً
    currentPose.angle += deltaAngle;
    
    // تطبيع الزاوية (0-360)
    while (currentPose.angle >= 360.0) currentPose.angle -= 360.0;
    while (currentPose.angle < 0.0) currentPose.angle += 360.0;
    
    // تحديث الموقع (مع الأخذ بعين الاعتبار الزاوية الحالية)
    float angleRad = currentPose.angle * DEG_TO_RAD;
    currentPose.x += deltaX * cos(angleRad) - deltaY * sin(angleRad);
    currentPose.y += deltaX * sin(angleRad) + deltaY * cos(angleRad);
    
    #if DEBUG_MODE
    // طباعة التحديث كل 20 ثانية فقط لتجنب إغراق السريال
    static unsigned long lastUpdatePrint = 0;
    if (millis() - lastUpdatePrint > 20000) {
        Serial.printf("🤖 Pose Updated: (%.1f, %.1f, %.1f°)\n", 
                      currentPose.x, currentPose.y, currentPose.angle);
        lastUpdatePrint = millis();
    }
    #endif
}

/**
 * تعيين موقع الروبوت (مطلق)
 */
void LidarManager::setPose(float x, float y, float angle) {
    currentPose.x = x;
    currentPose.y = y;
    currentPose.angle = angle;
    
    // ✅ تطبيع الزاوية (0-360)
    while (currentPose.angle >= 360.0) currentPose.angle -= 360.0;
    while (currentPose.angle < 0.0) currentPose.angle += 360.0;
    
    #if DEBUG_MODE
    // طباعة الموقع كل 2 ثانية فقط
    static unsigned long lastPosePrint = 0;
    if (millis() - lastPosePrint > 2000) {
        Serial.printf("🤖 Pose: (%.1f, %.1f, %.1f°)\n", 
                      currentPose.x, currentPose.y, currentPose.angle);
        lastPosePrint = millis();
    }
    #endif
}

/**
 * قراءة موقع الروبوت
 */
void LidarManager::getPose(float &x, float &y, float &angle) {
    x = currentPose.x;
    y = currentPose.y;
    angle = currentPose.angle;
}

/**
 * إعادة تعيين موقع الروبوت للأصل
 */
void LidarManager::resetPose() {
    currentPose.x = 0;
    currentPose.y = 0;
    currentPose.angle = 0;
    
    #if DEBUG_MODE
    Serial.println("🤖 Pose Reset to Origin (0, 0, 0°)");
    #endif
}

// ================================================================================================
// 📡 LD19/NMOD2 LIDAR SUPPORT
// ================================================================================================

/**
 * Get the detected lidar type
 */
LidarType LidarManager::getLidarType() {
    return detectedType;
}

/**
 * Get lidar type name as string
 */
String LidarManager::getLidarTypeName() {
    switch(detectedType) {
        case LIDAR_TYPE_RPLIDAR:
            return "RPLiDAR A1";
        case LIDAR_TYPE_LD19:
            return "LD19/NMOD2";
        default:
            return "Unknown";
    }
}

/**
 * CRC-16 Table for LD19/NMOD LiDAR
 */
static const uint16_t ld19CrcTable[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
    0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,
    0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,
    0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,
    0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
    0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
    0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,
    0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
    0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
    0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
    0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,
    0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
    0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,
    0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,
    0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,
    0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,
    0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
    0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,
    0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
    0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,
    0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
    0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
    0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0
};

/**
 * Calculate CRC-16 for LD19 packet
 */
uint16_t calcLD19Crc(uint8_t* data, int len) {
    uint16_t crc = 0;
    for(int i = 0; i < len; i++) {
        uint8_t index = (crc >> 8) ^ data[i];
        crc = (crc << 8) ^ ld19CrcTable[index];
    }
    return crc;
}

/**
 * Parse LD19 packet from buffer
 * Protocol: Header 55 AA 07 0C
 * Packet size: 44 bytes
 * Structure: Header(4) + StartAngle(2) + EndAngle(2) + Points(36) + Timestamp(2) + CRC(2)
 */
bool LidarManager::parseLD19Packet() {
    // Need at least packet size + some margin
    if(ld19BufferIndex < LD19_PACKET_SIZE + 4) {
        return false;
    }
    
    // Search for header: 55 AA 07 0C
    for(int i = 0; i < ld19BufferIndex - LD19_PACKET_SIZE; i++) {
        if(ld19Buffer[i] == 0x55 && 
           ld19Buffer[i+1] == 0xAA &&
           ld19Buffer[i+2] == 0x07 &&
           ld19Buffer[i+3] == 0x0C) {
            
            // Remove garbage data before header
            if(i > 0) {
                memmove(ld19Buffer, ld19Buffer + i, ld19BufferIndex - i);
                ld19BufferIndex -= i;
                i = 0;
            }
            
            // Verify we have enough data for full packet
            if(ld19BufferIndex < LD19_PACKET_SIZE) {
                return false;
            }
            
            // ⚠️ CRC Verification DISABLED - NMOD uses different CRC algorithm
            // TODO: Reverse-engineer correct CRC for NMOD LiDAR
            /*
            uint16_t packetCrc = (ld19Buffer[LD19_PACKET_SIZE - 1] << 8) | ld19Buffer[LD19_PACKET_SIZE - 2];
            uint16_t calculatedCrc = calcLD19Crc(ld19Buffer, LD19_PACKET_SIZE - 2);
            
            if(packetCrc != calculatedCrc) {
                // CRC failed - skip this packet
                #if DEBUG_MODE
                static unsigned long lastCrcError = 0;
                static int crcErrorCount = 0;
                crcErrorCount++;
                if(millis() - lastCrcError > 5000) {
                    Serial.printf("⚠️ LD19 CRC errors: %d (skipped)\n", crcErrorCount);
                    lastCrcError = millis();
                    crcErrorCount = 0;
                }
                #endif
                
                // Remove this bad packet and try next
                memmove(ld19Buffer, ld19Buffer + 4, ld19BufferIndex - 4);
                ld19BufferIndex -= 4;
                return false;
            }
            */
            
            // Extract start and end angles (bytes 4-7)
            uint16_t startAngleRaw = (ld19Buffer[5] << 8) | ld19Buffer[4];
            uint16_t endAngleRaw = (ld19Buffer[7] << 8) | ld19Buffer[6];
            
            float startAngle = startAngleRaw / 100.0;  // Degrees
            float endAngle = endAngleRaw / 100.0;      // Degrees
            
            // Calculate angle step between points
            float angleStep = 0;
            if(endAngle >= startAngle) {
                angleStep = (endAngle - startAngle) / (LD19_POINTS_PER_PACKET - 1);
            } else {
                // Handle wrap-around
                angleStep = (360.0 - startAngle + endAngle) / (LD19_POINTS_PER_PACKET - 1);
            }
            
            // Detect new rotation
            bool newRotation = (startAngle < 10 && ld19LastAngle > 350);
            if(newRotation) {
                updateZoneDistances();
            }
            ld19LastAngle = startAngle;
            
            // Process all 12 points in packet (starting at byte 8)
            for(int p = 0; p < LD19_POINTS_PER_PACKET; p++) {
                int offset = 8 + (p * 3);
                
                uint8_t distLow = ld19Buffer[offset];
                uint8_t distHigh = ld19Buffer[offset + 1];
                uint8_t intensity = ld19Buffer[offset + 2];
                
                uint16_t distRaw = (distHigh << 8) | distLow;
                float distance = distRaw / 10.0;  // mm to cm
                float angle = fmod(startAngle + (p * angleStep), 360.0);
                
                // ⚠️ Skip blind zone (robot body blocks LiDAR: 135° - 225°)
                if(angle >= 135.0 && angle <= 225.0) {
                    continue;  // Skip this point - robot body
                }
                
                // Filter invalid readings
                if(distance > 5 && distance < 1200) {
                    // Update point count
                    pointCount++;
                    
                    // Update min/max
                    if(distance < minDistance) minDistance = distance;
                    if(distance > maxDistance) maxDistance = distance;
                    
                    // Store in array with SMOOTHING (moving average)
                    int angleIndex = (int)(angle + 0.5) % 360;
                    
                    // Apply smoothing: new = alpha * new + (1-alpha) * old
                    const float SMOOTH_ALPHA = 0.3;  // Lower = more stable, slower response
                    if(scanData[angleIndex].valid && scanData[angleIndex].distance > 0) {
                        // Blend with previous reading
                        float oldDist = scanData[angleIndex].distance;
                        distance = SMOOTH_ALPHA * distance + (1.0 - SMOOTH_ALPHA) * oldDist;
                    }
                    
                    scanData[angleIndex].angle = angle;
                    scanData[angleIndex].distance = distance;
                    scanData[angleIndex].quality = intensity;
                    scanData[angleIndex].valid = true;
                }
            }
            
            // Remove processed packet from buffer
            memmove(ld19Buffer, ld19Buffer + LD19_PACKET_SIZE, ld19BufferIndex - LD19_PACKET_SIZE);
            ld19BufferIndex -= LD19_PACKET_SIZE;
            
            // Debug print every 200ms
            if(debugPrintEnabled && (millis() - lastUpdateTime >= 200)) {
                updateZoneDistances();
                
                int validCount = 0;
                for(int j = 0; j < MAX_POINTS; j++) {
                    if(scanData[j].valid && scanData[j].distance > 0) validCount++;
                }
                
                Serial.printf("📡 LD19: Points=%d, Valid=%d | Front=%.0fcm | Right=%.0fcm | Back=%.0fcm | Left=%.0fcm\n", 
                             pointCount, validCount, frontMinDist, rightMinDist, backMinDist, leftMinDist);
                
                lastUpdateTime = millis();
                pointCount = 0;
                minDistance = 9999.0;
                maxDistance = 0.0;
            }
            
            return true;  // Successfully parsed a packet
        }
    }
    
    // Buffer overflow protection - keep last portion if no header found
    if(ld19BufferIndex > LD19_BUFFER_SIZE - 100) {
        int keepFrom = ld19BufferIndex / 2;
        memmove(ld19Buffer, ld19Buffer + keepFrom, ld19BufferIndex - keepFrom);
        ld19BufferIndex -= keepFrom;
    }
    
    return false;
}

