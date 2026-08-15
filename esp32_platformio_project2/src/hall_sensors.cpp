#include "hall_sensors.h"
#include <EEPROM.h>
#include "driver/gpio.h"

// ================================================================================================
// 🧲 HALL SENSORS IMPLEMENTATION (Simplified - Manual Calibration Only)
// ================================================================================================

// متغيرات عامة للـ ISR
volatile long rightHallCount = 0;
volatile long leftHallCount = 0;
volatile bool rightA_state = false;
volatile bool leftA_state = false;
volatile bool ignoreHallCounts = false;

// مؤشر static للكلاس (للوصول من ISR)
static HallSensors* hallSensorsInstance = nullptr;

// ⚡ Macros للقراءة السريعة من GPIO (أسرع بـ 10x من digitalRead)
#define FAST_READ_RIGHT_A  ((GPIO.in >> HALL_RIGHT_A) & 0x1)
#define FAST_READ_RIGHT_B  ((GPIO.in >> HALL_RIGHT_B) & 0x1)
#define FAST_READ_LEFT_A   ((GPIO.in >> HALL_LEFT_A) & 0x1)
#define FAST_READ_LEFT_B   ((GPIO.in >> HALL_LEFT_B) & 0x1)

HallSensors::HallSensors() {
    distancePerPulse = 0.2; // 1 نبضة = 0.2 سم
    hallSensorsInstance = this;
}

void HallSensors::begin() {
    // إعداد الـ pins
    pinMode(HALL_RIGHT_A, INPUT_PULLUP);
    pinMode(HALL_RIGHT_B, INPUT_PULLUP);
    pinMode(HALL_LEFT_A, INPUT_PULLUP);
    pinMode(HALL_LEFT_B, INPUT_PULLUP);
    
    // قراءة الحالة الأولية
    rightA_state = digitalRead(HALL_RIGHT_A);
    leftA_state = digitalRead(HALL_LEFT_A);
    
    // تفعيل Interrupts على قناة A فقط
    attachInterrupt(digitalPinToInterrupt(HALL_RIGHT_A), rightHallA_ISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(HALL_LEFT_A), leftHallA_ISR, CHANGE);
    
    #if DEBUG_MODE
    Serial.println("✅ Hall Sensors initialized (Manual Mode Only)");
    #endif
}

void HallSensors::update() {
    // No complex processing needed - just counting pulses
}

// ================================================================================================
// 🧲 ISR FUNCTIONS (⚡ OPTIMIZED - Fast GPIO direct read)
// ================================================================================================

void IRAM_ATTR HallSensors::rightHallA_ISR() {
    if (ignoreHallCounts) return;
    
    // ⚡ استخدام GPIO direct read (أسرع بـ 10x من digitalRead)
    bool currentA = FAST_READ_RIGHT_A;
    bool currentB = FAST_READ_RIGHT_B;
    
    if (currentA != rightA_state) {
        // Quadrature decoding: اتجاه الدوران (معكوس - GPIO 15/4)
        rightHallCount += (currentA == currentB) ? 1 : -1;
        rightA_state = currentA;
    }
}

void IRAM_ATTR HallSensors::leftHallA_ISR() {
    if (ignoreHallCounts) return;
    
    // ⚡ استخدام GPIO direct read (أسرع بـ 10x من digitalRead)
    bool currentA = FAST_READ_LEFT_A;
    bool currentB = FAST_READ_LEFT_B;
    
    if (currentA != leftA_state) {
        // Quadrature decoding: اتجاه الدوران
        leftHallCount += (currentA == currentB) ? -1 : 1;
        leftA_state = currentA;
    }
}

// ================================================================================================
// 📊 COUNT & DISTANCE FUNCTIONS (🔒 Thread-safe atomic reads)
// ================================================================================================

void HallSensors::resetCounts() {
    noInterrupts();
    rightHallCount = 0;
    leftHallCount = 0;
    interrupts();
}

long HallSensors::getRightCount() {
    // 🔒 قراءة آمنة (atomic) من المتغير volatile
    noInterrupts();
    long count = rightHallCount;
    interrupts();
    return count;
}

long HallSensors::getLeftCount() {
    // 🔒 قراءة آمنة (atomic) من المتغير volatile
    noInterrupts();
    long count = leftHallCount;
    interrupts();
    return count;
}

float HallSensors::getDistance() {
    // 🔒 قراءة آمنة (atomic) من المتغيرات volatile
    noInterrupts();
    long avgCount = (rightHallCount + leftHallCount) / 2;
    interrupts();
    return avgCount * distancePerPulse;
}

void HallSensors::enableCounting() {
    ignoreHallCounts = false;
}

void HallSensors::disableCounting() {
    ignoreHallCounts = true;
}
