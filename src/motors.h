#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

// Forward declaration
class HallSensors;

// ================================================================================================
// 🤖 MOTOR CONTROL MODULE
// ================================================================================================

class MotorController {
private:
    int rightDirPin;
    int rightPwmPin;
    int leftDirPin;
    int leftPwmPin;
    int currentSpeed;
    
    // اتجاهات المحركات (قابلة للمعايرة)
    bool forwardRightDir;
    bool forwardLeftDir;
    bool backwardRightDir;
    bool backwardLeftDir;
    
    // Hall Sensors (للقراءة فقط)
    HallSensors* hallSensors;
    
    // 🔧 Manual Motor Calibration (معايرة يدوية)
    float rightMotorMultiplier;
    float leftMotorMultiplier;
    
    // 🎯 Dynamic Correction (تصحيح ديناميكي للمسافات الطويلة)
    bool dynamicCorrectionEnabled;
    long lastRightPulses;
    long lastLeftPulses;
    unsigned long lastCorrectionTime;
    
    // 🧭 Periodic Drift Correction (تصحيح دوري ذكي للانحراف)
    int driftDirection;                      // 0=off, 1=right, 2=left
    int driftCorrectionInterval;             // الفترة بين كل تصحيح (ms) - افتراضي 3000ms
    unsigned long lastDriftCorrectionTime;   // آخر مرة بدأ التصحيح
    bool driftCorrectionActive;              // هل التصحيح شغال الآن
    unsigned long driftCorrectionStartTime;  // متى بدأ التصحيح الحالي
    
public:
    MotorController();
    
    void begin();
    void setSpeed(int speed);
    int getSpeed();
    
    // حركات أساسية (4 اتجاهات)
    void forward();
    void backward();
    void turnLeft();
    void turnRight();
    void stop();
    void brake();  // فرملة نشطة (إيقاف فوري)
    
    // حركات قطرية (4 اتجاهات)
    void forwardRight();   // wr - قطري أمامي يمين
    void forwardLeft();    // wl - قطري أمامي يسار
    void backwardRight();  // sr - قطري خلفي يمين
    void backwardLeft();   // sl - قطري خلفي يسار
    
    // تحكم متقدم
    void setMotors(int rightSpeed, bool rightDir, int leftSpeed, bool leftDir);
    
    // معايرة الاتجاهات
    void setDirections(bool fwdRight, bool fwdLeft, bool bwdRight, bool bwdLeft);
    
    // Hall Sensors (للقراءة فقط)
    void setHallSensors(HallSensors* sensors);
    
    // 🔧 Manual Motor Calibration (معايرة يدوية للمحركات)
    void setRightMultiplier(float multiplier);   // ضبط نسبة محرك يمين (0.5 - 1.5)
    void setLeftMultiplier(float multiplier);    // ضبط نسبة محرك يسار (0.5 - 1.5)
    float getRightMultiplier();                  // الحصول على نسبة محرك يمين
    float getLeftMultiplier();                   // الحصول على نسبة محرك يسار
    void saveMotorCalibration();                 // حفظ المعايرة في EEPROM
    void loadMotorCalibration();                 // تحميل المعايرة من EEPROM
    void resetMotorCalibration();                // إعادة ضبط لـ 1.0
    
    // 🧭 Periodic Drift Correction (تصحيح دوري ذكي)
    void setDriftCorrection(int direction);      // 0=off, 1=right, 2=left
    void setDriftInterval(int intervalMs);       // ضبط الفترة بالميلي ثانية (1000-10000)
    int getDriftDirection();                     // الحصول على اتجاه الانحراف
    int getDriftInterval();                      // الحصول على الفترة بالميلي ثانية
    
    // 🎯 Dynamic Correction Control (التحكم بالتصحيح الديناميكي)
    void enableDynamicCorrection(bool enable);   // تفعيل/تعطيل التصحيح التلقائي
    bool isDynamicCorrectionEnabled();           // الحصول على حالة التصحيح التلقائي
    
    // 📍 Pulse-based Movement (التحريك بالنبضات)
    void moveByPulses(int pulses, int direction); // التحريك بعدد نبضات محدد
    void updatePulseMovement();                   // تحديث حالة الحركة (يُستدعى في loop)
    bool isMovingByPulses();                      // هل الروبوت يتحرك بالنبضات؟
    void stopPulseMovement();                     // إيقاف الحركة بالنبضات
    bool isMoving();                              // هل الروبوت يتحرك (أي نوع حركة)؟
    
    // 🗺️ Path Queue System (نظام قائمة المسار)
    void addPathStep(int pulses, int direction);  // إضافة خطوة للمسار
    void clearPath();                             // مسح المسار
    void startPath();                             // بدء تنفيذ المسار
    void stopPath();                              // إيقاف المسار
    bool isPathActive();                          // هل المسار قيد التنفيذ؟
    int getPathStepsCount();                      // عدد الخطوات المتبقية
    
    // 🔁 Path Repeat System (نظام تكرار المسار)
    void setPathRepeat(bool enable);              // تفعيل/تعطيل التكرار
    bool isPathRepeating();                       // هل التكرار مفعل؟
    
    // ⏸️ Path Pause/Resume System (نظام الإيقاف المؤقت)
    void pausePath();                             // إيقاف مؤقت للمسار
    void resumePath();                            // استئناف المسار
    bool isPathPaused();                          // هل المسار موقف مؤقتاً؟
    
    // 🛑 Brake Control (التحكم في الفرملة النشطة)
    void enableBrake(bool enable);                // تفعيل/تعطيل الفرملة النشطة
    bool isBrakeEnabled();                        // هل الفرملة النشطة مفعلة؟
    void setBrakePower(int power);                // ضبط قوة الفرملة (0-255)
    int getBrakePower();                          // الحصول على قوة الفرملة
    
private:
    // 📍 Pulse Movement State
    bool pulseMovementActive;
    long targetPulses;
    long startRightPulses;
    long startLeftPulses;
    int movementDirection; // 0=forward, 1=backward, 2=left, 3=right
    long pausedTraveledPulses; // النبضات المقطوعة عند الـ pause
    
    // 🗺️ Path Queue State
    struct PathStep {
        int pulses;
        int direction;
    };
    PathStep pathQueue[20];  // قائمة تحتوي 20 خطوة كحد أقصى
    int pathQueueSize;
    int currentPathStep;
    bool pathActive;
    
    // 🔁 Path Repeat State
    bool pathRepeatEnabled;
    PathStep originalPath[20];  // حفظ المسار الأصلي
    int originalPathSize;
    bool isReversing;           // هل نحن في مرحلة الرجوع
    
    // ⏸️ Path Pause State
    bool pathPaused;
    
    // 🛑 Brake State
    bool brakeEnabled;
    int brakeSpeed;  // قوة الفرملة (0-255)
    
    // 🚦 Movement State Tracking
    bool currentlyMoving;
    unsigned long lastStopTime;
    
    // Helper للتكرار
    void reversePathAndTurn();  // عكس المسار + لفة 180
    int reverseDirection(int dir); // عكس اتجاه خطوة واحدة
    
    // Helper للتصحيح التلقائي
    void applyDynamicCorrection(int &rightSpeed, int &leftSpeed);
    
    // Helper للتصحيح الدوري
    void applyDriftCorrection(int &rightSpeed, int &leftSpeed);
    
    // Helper لتصحيح اللفّات (يمين/يسار)
    void applyTurnCorrection(int &rightSpeed, int &leftSpeed);
};

extern MotorController motors;

#endif

