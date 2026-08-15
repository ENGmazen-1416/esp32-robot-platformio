#include "battery.h"
#include "config.h"
#include <algorithm>

// ================================================================================================
// ⚡ BATTERY SENSOR IMPLEMENTATION
// ================================================================================================

// ثوابت القراءة (مثل الكود الأصلي)
const float BATT_R1 = 220000.0;
const float BATT_R2 = 10000.0;
const float BATT_VREF = 3.3;
const int BATT_SAMPLES = 30;
const float BATT_ALPHA = 0.3;

// معايرة ديناميكية (مرحلتين)
const float BATT_CALIBRATION_STARTUP = 1.35;   // أول 10 ثواني
const float BATT_CALIBRATION_NORMAL = 1.40;    // بعد 10 ثواني
const unsigned long CALIBRATION_SWITCH_TIME = 10000;  // 10 ثواني

float currentCalibration = BATT_CALIBRATION_STARTUP;
unsigned long startupTime = 0;
bool calibrationSwitched = false;

// مستويات البطارية (3S LiPo / 12V)
const float BATT_EMPTY = 10.60;      // 0% - فارغة
const float BATT_LOW = 11.10;        // ~20% - منخفضة
const float BATT_MEDIUM = 11.60;     // ~50% - متوسطة
const float BATT_GOOD = 12.30;       // ~80% - جيدة
const float BATT_FULL = 12.90;       // 100% - ممتلئة

// Global instance
BatterySensor batterySensor;

BatterySensor::BatterySensor() {
    analogPin = 34;
    filteredVoltage = 0;
    lastReadTime = 0;
}

void BatterySensor::begin(uint8_t voltagePin) {
    analogPin = voltagePin;
    
    // إعداد ADC
    analogSetPinAttenuation(analogPin, ADC_11db);
    
    // تسجيل وقت البداية للمعايرة الديناميكية
    startupTime = millis();
    currentCalibration = BATT_CALIBRATION_STARTUP;
    calibrationSwitched = false;
    
    // قراءة أولية
    filteredVoltage = readVoltageRaw();
    lastReadTime = millis();
    
    #if DEBUG_MODE
    Serial.println("✅ Battery Sensor initialized");
    Serial.printf("⚡ Initial voltage: %.2fV (Calibration: %.2f)\n", filteredVoltage, currentCalibration);
    Serial.println("⏳ Using startup calibration for 10 seconds...");
    #endif
}

float BatterySensor::readVoltageRaw() {
    // نطاق القراءات الصحيحة لبطارية 4S (10V-17V)
    // Raw للـ 10V ≈ 350, Raw للـ 17V ≈ 750
    const int MIN_VALID_RAW = 300;
    const int MAX_VALID_RAW = 900;
    
    const int TOTAL_SAMPLES = 100;
    int validReadings[TOTAL_SAMPLES];
    int validCount = 0;
    
    // جمع العينات مع فلترة
    for (int i = 0; i < TOTAL_SAMPLES; i++) {
        int reading = analogRead(analogPin);
        
        // قبول القراءات ضمن النطاق الصحيح فقط
        if (reading >= MIN_VALID_RAW && reading <= MAX_VALID_RAW) {
            validReadings[validCount++] = reading;
        }
        
        delay(2);  // تأخير بين القراءات
    }
    
    // إذا لا توجد قراءات صحيحة، ارجع آخر قيمة
    if (validCount == 0) {
        #if DEBUG_MODE
        Serial.println("⚠️ No valid ADC readings!");
        #endif
        return filteredVoltage;  // آخر قيمة صحيحة
    }
    
    // ترتيب القراءات الصحيحة
    std::sort(validReadings, validReadings + validCount);
    
    // أخذ الوسيط (median)
    float raw;
    if (validCount >= 3) {
        // أخذ متوسط الثلث الأوسط
        int start = validCount / 3;
        int end = validCount * 2 / 3;
        long total = 0;
        for (int i = start; i < end; i++) {
            total += validReadings[i];
        }
        raw = total / (float)(end - start);
    } else {
        raw = validReadings[validCount / 2];  // الوسيط
    }
    
    // التبديل للمعايرة العادية بعد 10 ثواني
    if (!calibrationSwitched && (millis() - startupTime) >= CALIBRATION_SWITCH_TIME) {
        calibrationSwitched = true;
        currentCalibration = BATT_CALIBRATION_NORMAL;
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.printf("🔄 Calibration switched to: %.2f\n", currentCalibration);
        Serial.println("═══════════════════════════════════════");
        #endif
    }
    
    float Vout = (raw * BATT_VREF) / 4095.0;
    float Vin = Vout * (BATT_R1 + BATT_R2) / BATT_R2;
    float finalV = Vin * currentCalibration;
    
    #if DEBUG_MODE
    Serial.printf("📊 Valid=%d/%d, Raw=%.0f, Cal=%.2f, Final=%.2fV\n", 
                  validCount, TOTAL_SAMPLES, raw, currentCalibration, finalV);
    #endif
    
    return finalV;
}

void BatterySensor::update() {
    // قراءة كل 5 ثواني
    if (millis() - lastReadTime >= 5000) {
        float Vin = readVoltageRaw();
        filteredVoltage = (BATT_ALPHA * Vin) + ((1 - BATT_ALPHA) * filteredVoltage);
        lastReadTime = millis();
        
        #if DEBUG_MODE
        int percent = getBatteryPercentage();
        float cellVoltage = filteredVoltage / 3.0;  // 3S battery
        
        Serial.println("═══════════════════════════════════════");
        Serial.printf("🔋 Battery: %.2fV | %d%%\n", filteredVoltage, percent);
        Serial.printf("⚡ Per Cell: %.2fV (3S)\n", cellVoltage);
        
        if (filteredVoltage <= BATT_EMPTY) {
            Serial.println("🔴 Status: CRITICAL - Charge NOW!");
        } else if (filteredVoltage <= BATT_LOW) {
            Serial.println("🟠 Status: LOW - Need charging");
        } else if (filteredVoltage <= BATT_MEDIUM) {
            Serial.println("🟡 Status: MEDIUM");
        } else if (filteredVoltage <= BATT_GOOD) {
            Serial.println("🟢 Status: GOOD");
        } else {
            Serial.println("🟢 Status: FULL");
        }
        Serial.println("═══════════════════════════════════════");
        #endif
    }
}

float BatterySensor::getVoltage() {
    return readVoltageRaw();
}

float BatterySensor::getFilteredVoltage() {
    return filteredVoltage;
}

int BatterySensor::getBatteryPercentage() {
    // 10.60V = 0%, 12.90V = 100%
    float percentage = ((filteredVoltage - BATT_EMPTY) / (BATT_FULL - BATT_EMPTY)) * 100.0;
    return constrain((int)percentage, 0, 100);
}

bool BatterySensor::isLowBattery() {
    return filteredVoltage > 0 && filteredVoltage <= BATT_LOW;
}

