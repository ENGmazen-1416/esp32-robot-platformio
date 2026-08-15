#include "sensors.h"
#include "config.h"

// ================================================================================================
// 📏 SENSOR IMPLEMENTATION
// ================================================================================================

SensorManager::SensorManager() {
    trigPin = ULTRASONIC_TRIG;
    echoPin = ULTRASONIC_ECHO;
    lastUpdateTime = 0;
    currentDistance = 0;
}

void SensorManager::begin() {
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);
    
    #if DEBUG_MODE
    Serial.println("✅ Sensors initialized");
    #endif
}

void SensorManager::update() {
    // تحديث الحساس كل SENSOR_UPDATE_INTERVAL
    if (millis() - lastUpdateTime >= SENSOR_UPDATE_INTERVAL) {
        currentDistance = measureDistance();
        lastUpdateTime = millis();
    }
}

int SensorManager::getDistance() {
    return currentDistance;
}

int SensorManager::measureDistance() {
    // قراءة واحدة سريعة (أقصى سرعة!)
    
    // إرسال نبضة
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    
    // قراءة الصدى
    unsigned long duration = pulseIn(echoPin, HIGH, 15000); // timeout 15ms
    
    int finalDistance;
    
    if (duration == 0) {
        // لا يوجد شيء أمام الحساس
        finalDistance = MAX_DISTANCE;
    } else {
        float distance = duration * 0.034 / 2;
        
        // فحص صحة القراءة
        if (distance >= 2 && distance <= MAX_DISTANCE) {
            finalDistance = (int)distance;
        } else {
            finalDistance = MAX_DISTANCE;
        }
    }
    
    // #if DEBUG_MODE
    // Serial.printf("📏 Distance: %d cm\n", finalDistance);
    // #endif
    
    return finalDistance;
}

