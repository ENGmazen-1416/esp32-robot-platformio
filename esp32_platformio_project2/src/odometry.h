#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <Arduino.h>

// ================================================================================================
// 📐 ODOMETRY MODULE - Robot Position Tracking
// ================================================================================================

class Odometry {
private:
    // معلومات الروبوت (هاردوير)
    float pulsesPerRevolution;    // نبضة لكل دورة (52)
    float wheelCircumference;     // محيط العجلة (16 سم)
    float wheelbase;              // المسافة بين العجلتين (16.5 سم)
    float distancePerPulse;       // مسافة لكل نبضة (محسوبة)
    
    // آخر قراءة للنبضات
    long lastRightPulses;
    long lastLeftPulses;
    
    // الموقع الحالي (محلي)
    float x;           // سم
    float y;           // سم
    float theta;       // راديان
    
    // إحصائيات (للتصحيح والمراقبة)
    float totalDistance;     // المسافة الكلية المقطوعة
    float totalRotation;     // الدوران الكلي (درجات)
    unsigned long lastUpdateTime;
    
public:
    Odometry();
    
    /**
     * تهيئة نظام الـ Odometry
     * ppr: Pulses Per Revolution (نبضة/دورة)
     * circumference: محيط العجلة (سم)
     * wb: Wheelbase - المسافة بين العجلتين (سم)
     */
    void begin(float ppr, float circumference, float wb);
    
    /**
     * تحديث الموقع من Hall Sensors
     * rightPulses: النبضات الحالية للعجلة اليمنى
     * leftPulses: النبضات الحالية للعجلة اليسرى
     */
    void update(long rightPulses, long leftPulses);
    
    /**
     * إعادة تعيين الموقع للأصل (0, 0, 0)
     */
    void reset();
    
    /**
     * تعيين موقع مطلق
     */
    void setPose(float newX, float newY, float newTheta);
    
    /**
     * الحصول على الموقع الحالي
     * x, y: بالسم
     * thetaDegrees: بالدرجات (0-360)
     */
    void getPose(float &outX, float &outY, float &outTheta);
    
    /**
     * الحصول على الإحصائيات
     */
    float getTotalDistance();      // المسافة الكلية (سم)
    float getTotalRotation();      // الدوران الكلي (درجات)
    
    /**
     * معلومات للتصحيح
     */
    String getDebugInfo();
};

extern Odometry odometry;

#endif

