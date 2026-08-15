#include "odometry.h"
#include "config.h"

// ================================================================================================
// 📐 ODOMETRY IMPLEMENTATION
// ================================================================================================

#define DEG_TO_RAD (PI / 180.0)
#define RAD_TO_DEG (180.0 / PI)

Odometry::Odometry() {
    pulsesPerRevolution = 52.0;
    wheelCircumference = 16.0;
    wheelbase = 16.5;
    distancePerPulse = 0.0;
    
    lastRightPulses = 0;
    lastLeftPulses = 0;
    
    x = 0.0;
    y = 0.0;
    theta = 0.0;
    
    totalDistance = 0.0;
    totalRotation = 0.0;
    lastUpdateTime = 0;
}

void Odometry::begin(float ppr, float circumference, float wb) {
    pulsesPerRevolution = ppr;
    wheelCircumference = circumference;
    wheelbase = wb;
    
    // حساب المسافة لكل نبضة
    distancePerPulse = wheelCircumference / pulsesPerRevolution;
    
    // إعادة التعيين (x, y, theta = 0, لكن lastPulses تبقى كما هي)
    reset();
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    Serial.println("📐 Odometry Initialized");
    Serial.printf("   Pulses/Rev: %.0f\n", pulsesPerRevolution);
    Serial.printf("   Wheel Circumference: %.2f cm\n", wheelCircumference);
    Serial.printf("   Wheelbase: %.2f cm\n", wheelbase);
    Serial.printf("   Distance/Pulse: %.4f cm\n", distancePerPulse);
    Serial.println("   ⚠️ First update() will sync with current pulses");
    Serial.println("═══════════════════════════════════════");
    #endif
}

void Odometry::update(long rightPulses, long leftPulses) {
    // في أول استدعاء (بعد begin أو reset)، نضبط lastPulses بدون حساب حركة
    if (lastRightPulses == 0 && lastLeftPulses == 0 && lastUpdateTime == 0) {
        lastRightPulses = rightPulses;
        lastLeftPulses = leftPulses;
        lastUpdateTime = millis();
        
        #if DEBUG_MODE
        Serial.printf("📐 Odometry synced: R=%ld, L=%ld\n", rightPulses, leftPulses);
        #endif
        return;
    }
    
    // حساب التغيير في النبضات
    long deltaRight = rightPulses - lastRightPulses;
    long deltaLeft = leftPulses - lastLeftPulses;
    
    // ⚠️ حماية من القفزات الكبيرة (أكثر من 1000 نبضة في مرة = خطأ)
    if (abs(deltaRight) > 1000 || abs(deltaLeft) > 1000) {
        #if DEBUG_MODE
        Serial.printf("⚠️ Odometry: Large jump detected (ΔR=%ld, ΔL=%ld) - Skipping!\n", deltaRight, deltaLeft);
        #endif
        lastRightPulses = rightPulses;
        lastLeftPulses = leftPulses;
        return;
    }
    
    // تحديث آخر قراءة
    lastRightPulses = rightPulses;
    lastLeftPulses = leftPulses;
    
    // إذا لم يكن هناك حركة، لا نفعل شيء
    if (deltaRight == 0 && deltaLeft == 0) {
        return;
    }
    
    // حساب المسافة المقطوعة لكل عجلة (بالسم)
    float distRight = deltaRight * distancePerPulse;
    float distLeft = deltaLeft * distancePerPulse;
    
    // حساب المسافة المتوسطة والدوران (Differential Drive Kinematics)
    float distCenter = (distRight + distLeft) / 2.0;
    float deltaTheta = (distRight - distLeft) / wheelbase;  // راديان
    
    // تحديث الزاوية
    theta += deltaTheta;
    
    // تطبيع الزاوية (-PI to PI)
    while (theta > PI) theta -= 2.0 * PI;
    while (theta < -PI) theta += 2.0 * PI;
    
    // تحديث الموقع (Integration)
    // نستخدم متوسط الزاوية للحركة (أدق من استخدام الزاوية النهائية فقط)
    float avgTheta = theta - (deltaTheta / 2.0);
    x += distCenter * cos(avgTheta);
    y += distCenter * sin(avgTheta);
    
    // تحديث الإحصائيات
    totalDistance += abs(distCenter);
    totalRotation += abs(deltaTheta * RAD_TO_DEG);
    
    lastUpdateTime = millis();
    
    #if DEBUG_MODE
    // طباعة التحديث كل 500ms
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 500) {
        float thetaDeg = theta * RAD_TO_DEG;
        while (thetaDeg < 0) thetaDeg += 360.0;
        while (thetaDeg >= 360.0) thetaDeg -= 360.0;
        Serial.printf("🤖 Odom: X=%.1f Y=%.1f θ=%.1f° | ΔR=%ld ΔL=%ld | Δ=%.1fcm\n",
                     x, y, thetaDeg, deltaRight, deltaLeft, distCenter);
        lastPrint = millis();
    }
    #endif
}

void Odometry::reset() {
    x = 0.0;
    y = 0.0;
    theta = 0.0;
    totalDistance = 0.0;
    totalRotation = 0.0;
    lastRightPulses = 0;
    lastLeftPulses = 0;
    lastUpdateTime = 0;  // ✅ يسمح لـ update() بمزامنة النبضات في أول استدعاء
    
    #if DEBUG_MODE
    Serial.println("🔄 Odometry reset to origin (0, 0, 0°)");
    #endif
}

void Odometry::setPose(float newX, float newY, float newTheta) {
    x = newX;
    y = newY;
    theta = newTheta * DEG_TO_RAD;  // تحويل من درجات لراديان
    
    // تطبيع الزاوية
    while (theta > PI) theta -= 2.0 * PI;
    while (theta < -PI) theta += 2.0 * PI;
    
    #if DEBUG_MODE
    Serial.printf("📍 Odometry pose set: (%.1f, %.1f, %.1f°)\n", x, y, newTheta);
    #endif
}

void Odometry::getPose(float &outX, float &outY, float &outTheta) {
    outX = x;
    outY = y;
    
    // تطبيع theta أولاً في النطاق -PI to PI
    float normalizedTheta = theta;
    while (normalizedTheta > PI) normalizedTheta -= 2.0 * PI;
    while (normalizedTheta < -PI) normalizedTheta += 2.0 * PI;
    
    // تحويل من راديان لدرجات
    outTheta = normalizedTheta * RAD_TO_DEG;
    
    // تطبيع الزاوية (0-360)
    while (outTheta < 0) outTheta += 360.0;
    while (outTheta >= 360.0) outTheta -= 360.0;
}

float Odometry::getTotalDistance() {
    return totalDistance;
}

float Odometry::getTotalRotation() {
    return totalRotation;
}

String Odometry::getDebugInfo() {
    float thetaDeg = theta * RAD_TO_DEG;
    while (thetaDeg < 0) thetaDeg += 360.0;
    while (thetaDeg >= 360.0) thetaDeg -= 360.0;
    
    String info = "Odometry:\n";
    info += "  Position: (" + String(x, 1) + ", " + String(y, 1) + ") cm\n";
    info += "  Angle: " + String(thetaDeg, 1) + "°\n";
    info += "  Total Distance: " + String(totalDistance, 1) + " cm\n";
    info += "  Total Rotation: " + String(totalRotation, 1) + "°\n";
    info += "  Last Update: " + String(millis() - lastUpdateTime) + " ms ago\n";
    info += "  Pulses: R=" + String(lastRightPulses) + " L=" + String(lastLeftPulses);
    
    return info;
}

