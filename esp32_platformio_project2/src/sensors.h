#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>

// ================================================================================================
// 📏 SENSOR MODULE
// ================================================================================================

class SensorManager {
private:
    int trigPin;
    int echoPin;
    unsigned long lastUpdateTime;
    int currentDistance;
    
public:
    SensorManager();
    
    void begin();
    void update();  // يتم استدعاؤها في loop()
    int getDistance();
    
private:
    int measureDistance();
};

extern SensorManager sensors;

#endif

