#ifndef HALL_SENSORS_H
#define HALL_SENSORS_H

#include <Arduino.h>
#include "config.h"

class HallSensors {
public:
    HallSensors();
    
    // التهيئة
    void begin();
    
    // التحديث
    void update();
    
    // إعادة تعيين العدادات
    void resetCounts();
    
    // الحصول على القيم (⚡ OPTIMIZED - Atomic reads for thread safety)
    long getRightCount();     // 🔒 Thread-safe atomic read
    long getLeftCount();      // 🔒 Thread-safe atomic read
    float getDistance();      // 🔒 Thread-safe atomic read
    
    // تعطيل/تفعيل العد
    void enableCounting();
    void disableCounting();
    
    // دوال ISR (⚡ OPTIMIZED - Fast GPIO direct read, 10x faster than digitalRead)
    static void IRAM_ATTR rightHallA_ISR();  // ⚡ Uses direct GPIO register access
    static void IRAM_ATTR leftHallA_ISR();   // ⚡ Uses direct GPIO register access
    
private:
    // Distance calculation
    float distancePerPulse;  // سم لكل نبضة
};

// متغيرات عامة للـ ISR
extern volatile long rightHallCount;
extern volatile long leftHallCount;
extern volatile bool rightA_state;
extern volatile bool leftA_state;
extern volatile bool ignoreHallCounts;

#endif

