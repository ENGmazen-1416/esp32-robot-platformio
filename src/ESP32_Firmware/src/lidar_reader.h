#ifndef LIDAR_READER_H
#define LIDAR_READER_H

#include <Arduino.h>
#include "config.h"

// بنية نقطة ليزر واحدة
struct ScanPoint {
    float angle;      // الزاوية بالدرجات (0-360)
    float distance;   // المسافة بالمليمتر
    uint8_t quality;  // جودة القراءة (0-15)
};

class LidarReader {
public:
    void begin();
    void stop();
    bool readScan();                           // قراءة دورة كاملة
    ScanPoint* getPoints();                    // مؤشر لمصفوفة النقاط
    int getPointCount();                       // عدد النقاط في آخر دورة
    float getScanRate();                       // معدل الدوران Hz
    bool isRunning();

private:
    HardwareSerial lidarSerial = HardwareSerial(2);
    ScanPoint points[MAX_SCAN_POINTS];
    int pointCount = 0;
    bool running = false;
    unsigned long lastScanTime = 0;
    float scanRate = 0;

    void startMotor();
    void stopMotor();
    void sendCommand(uint8_t cmd);
    bool waitForResponse(uint8_t* header, int timeout = 1000);
    void startScan();
};

#endif
