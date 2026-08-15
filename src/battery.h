#ifndef BATTERY_H
#define BATTERY_H

#include <Arduino.h>

// ================================================================================================
// ⚡ BATTERY SENSOR MODULE
// ================================================================================================

class BatterySensor {
private:
    // المتغيرات
    uint8_t analogPin;
    float filteredVoltage;
    unsigned long lastReadTime;
    
    // دالة القراءة الداخلية
    float readVoltageRaw();

public:
    BatterySensor();
    
    // التهيئة
    void begin(uint8_t voltagePin);
    
    // التحديث (يجب استدعاؤها في loop)
    void update();
    
    // قراءة الفولت
    float getVoltage();
    float getFilteredVoltage();
    
    // نسبة البطارية (10.60V = 0%, 12.90V = 100%)
    int getBatteryPercentage();
    
    // حالة البطارية
    bool isLowBattery();
};

// Global instance
extern BatterySensor batterySensor;

#endif

