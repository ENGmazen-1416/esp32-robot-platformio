#include "lidar_reader.h"

// أوامر بروتوكول RPLiDAR A1
#define RPLIDAR_CMD_SYNC_BYTE   0xA5
#define RPLIDAR_CMD_STOP        0x25
#define RPLIDAR_CMD_SCAN        0x20
#define RPLIDAR_CMD_RESET       0x40
#define RPLIDAR_CMD_GET_HEALTH  0x52

void LidarReader::begin() {
    // تشغيل UART2 للتواصل مع اللايدر
    lidarSerial.begin(LIDAR_BAUD_RATE, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
    delay(100);

    // إعداد PWM لموتور اللايدر
    startMotor();
    delay(500);

    // بدء المسح
    startScan();
    running = true;

    if (DEBUG_MODE) {
        Serial.println("[LiDAR] ✅ RPLiDAR A1 initialized");
    }
}

void LidarReader::stop() {
    sendCommand(RPLIDAR_CMD_STOP);
    stopMotor();
    running = false;

    if (DEBUG_MODE) {
        Serial.println("[LiDAR] 🛑 Stopped");
    }
}

void LidarReader::startMotor() {
    ledcSetup(LIDAR_MOTOR_PWM_CH, LIDAR_MOTOR_FREQ, 8);
    ledcAttachPin(LIDAR_MOTOR_PIN, LIDAR_MOTOR_PWM_CH);
    ledcWrite(LIDAR_MOTOR_PWM_CH, LIDAR_MOTOR_SPEED);
}

void LidarReader::stopMotor() {
    ledcWrite(LIDAR_MOTOR_PWM_CH, 0);
}

void LidarReader::sendCommand(uint8_t cmd) {
    lidarSerial.write(RPLIDAR_CMD_SYNC_BYTE);
    lidarSerial.write(cmd);
}

void LidarReader::startScan() {
    // إيقاف أي عملية سابقة
    sendCommand(RPLIDAR_CMD_STOP);
    delay(20);

    // تنظيف الباف
    while (lidarSerial.available()) lidarSerial.read();

    // إرسال أمر المسح
    sendCommand(RPLIDAR_CMD_SCAN);

    // انتظار رد الـ descriptor (7 bytes)
    uint8_t header[7];
    unsigned long start = millis();
    int idx = 0;
    while (idx < 7 && millis() - start < 2000) {
        if (lidarSerial.available()) {
            header[idx++] = lidarSerial.read();
        }
    }

    if (DEBUG_MODE) {
        Serial.printf("[LiDAR] Scan descriptor received (%d bytes)\n", idx);
    }
}

bool LidarReader::readScan() {
    if (!running) return false;

    // مصفوفة مؤقتة لتجميع نقاط الدورة
    ScanPoint tempPoints[MAX_SCAN_POINTS];
    int tempCount = 0;
    bool scanComplete = false;

    // نقرأ نقاط حتى نكمل دورة (نقطة Start جديدة)
    unsigned long timeout = millis() + 500; // حد أقصى 500ms لكل دورة

    while (millis() < timeout && !scanComplete) {
        if (lidarSerial.available() < 5) {
            delay(1);
            continue;
        }

        // كل حزمة بيانات = 5 bytes في بروتوكول RPLiDAR
        uint8_t byte0 = lidarSerial.read();  // quality(6) | S_inv(1) | S(1)
        uint8_t byte1 = lidarSerial.read();  // angle[6:0] | check(1)
        uint8_t byte2 = lidarSerial.read();  // angle[14:7]
        uint8_t byte3 = lidarSerial.read();  // distance[7:0]
        uint8_t byte4 = lidarSerial.read();  // distance[15:8]

        // فحص التحقق: check bit يجب أن يكون 1
        if (!(byte1 & 0x01)) continue;

        // استخراج بت البداية (Start flag)
        bool isStart = byte0 & 0x01;

        // إذا وصلنا لبداية دورة جديدة وعندنا نقاط محفوظة
        if (isStart && tempCount > 0) {
            scanComplete = true;
        }

        // استخراج الجودة
        uint8_t quality = (byte0 >> 2) & 0x3F;

        // استخراج الزاوية (بالدرجات) - مقسومة على 64 حسب البروتوكول
        float angle = ((byte2 << 7) | (byte1 >> 1)) / 64.0f;

        // استخراج المسافة (بالمليمتر) - مقسومة على 4 حسب البروتوكول
        float distance = ((byte4 << 8) | byte3) / 4.0f;

        // حفظ النقطة إذا الجودة مقبولة والمسافة > 0
        if (quality > 0 && distance > 0 && tempCount < MAX_SCAN_POINTS) {
            tempPoints[tempCount].angle = angle;
            tempPoints[tempCount].distance = distance;
            tempPoints[tempCount].quality = quality;
            tempCount++;
        }
    }

    // لدينا دورة كاملة
    if (scanComplete && tempCount > 10) {
        // نسخ النقاط للمصفوفة الرئيسية
        memcpy(points, tempPoints, sizeof(ScanPoint) * tempCount);
        pointCount = tempCount;

        // حساب معدل الدوران
        unsigned long now = millis();
        if (lastScanTime > 0) {
            scanRate = 1000.0f / (now - lastScanTime);
        }
        lastScanTime = now;

        return true;
    }

    return false;
}

ScanPoint* LidarReader::getPoints() {
    return points;
}

int LidarReader::getPointCount() {
    return pointCount;
}

float LidarReader::getScanRate() {
    return scanRate;
}

bool LidarReader::isRunning() {
    return running;
}
