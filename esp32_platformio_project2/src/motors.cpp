#include "motors.h"
#include "config.h"
#include "hall_sensors.h"
#include <EEPROM.h>

// ================================================================================================
// 🤖 MOTOR CONTROL IMPLEMENTATION
// ================================================================================================

MotorController::MotorController() {
    rightDirPin = MOTOR_RIGHT_DIR;
    rightPwmPin = MOTOR_RIGHT_PWM;
    leftDirPin = MOTOR_LEFT_DIR;
    leftPwmPin = MOTOR_LEFT_PWM;
    currentSpeed = DEFAULT_SPEED;
    
    // تحميل الاتجاهات الافتراضية من config.h
    forwardRightDir = FORWARD_RIGHT_DIR;
    forwardLeftDir = FORWARD_LEFT_DIR;
    backwardRightDir = BACKWARD_RIGHT_DIR;
    backwardLeftDir = BACKWARD_LEFT_DIR;
    
    // Hall Sensors
    hallSensors = nullptr;
    
    // 🔧 Manual Motor Calibration - القيم الافتراضية
    rightMotorMultiplier = DEFAULT_MOTOR_MULTIPLIER;
    leftMotorMultiplier = DEFAULT_MOTOR_MULTIPLIER;
    
    // 🎯 Dynamic Correction
    dynamicCorrectionEnabled = false;  // معطل افتراضياً
    lastRightPulses = 0;
    lastLeftPulses = 0;
    lastCorrectionTime = 0;
    
    // 🧭 Periodic Drift Correction
    driftDirection = 0;                // off by default
    driftCorrectionInterval = 3000;    // 3 ثواني افتراضياً
    lastDriftCorrectionTime = 0;
    driftCorrectionActive = false;
    driftCorrectionStartTime = 0;
    
    // 📍 Pulse Movement
    pulseMovementActive = false;
    targetPulses = 0;
    startRightPulses = 0;
    startLeftPulses = 0;
    movementDirection = 0;
    pausedTraveledPulses = 0;
    
    // 🚦 Movement State Tracking
    currentlyMoving = false;
    lastStopTime = 0;
    
    // 🗺️ Path Queue
    pathQueueSize = 0;
    currentPathStep = 0;
    pathActive = false;
    
    // 🔁 Path Repeat
    pathRepeatEnabled = false;
    originalPathSize = 0;
    isReversing = false;
    
    // ⏸️ Path Pause
    pathPaused = false;
    
    // 🛑 Brake
    brakeEnabled = true;  // مفعّل افتراضياً
    brakeSpeed = 100;     // قوة الفرملة الافتراضية
}

void MotorController::begin() {
    // إعداد أطراف الاتجاه
    pinMode(rightDirPin, OUTPUT);
    pinMode(leftDirPin, OUTPUT);
    
    // إعداد PWM للمحركات
    ledcSetup(PWM_CHANNEL_RIGHT, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(rightPwmPin, PWM_CHANNEL_RIGHT);
    
    ledcSetup(PWM_CHANNEL_LEFT, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(leftPwmPin, PWM_CHANNEL_LEFT);
    
    // إيقاف المحركات في البداية
    stop();
    
    // 🔧 تحميل المعايرة اليدوية من EEPROM
    loadMotorCalibration();
    
    #if DEBUG_MODE
    Serial.println("✅ Motors initialized");
    Serial.printf("   PWM Freq: %d Hz, Resolution: %d-bit\n", PWM_FREQ, PWM_RESOLUTION);
    Serial.printf("   Right Channel: %d, Left Channel: %d\n", PWM_CHANNEL_RIGHT, PWM_CHANNEL_LEFT);
    Serial.printf("   🔧 Motor Calibration: Right=%.2f, Left=%.2f\n", rightMotorMultiplier, leftMotorMultiplier);
    #endif
}

void MotorController::setSpeed(int speed) {
    // التأكد من أن السرعة ضمن النطاق المسموح
    if (speed < MIN_SPEED) speed = MIN_SPEED;
    if (speed > MAX_SPEED) speed = MAX_SPEED;
    currentSpeed = speed;
}

int MotorController::getSpeed() {
    return currentSpeed;
}

void MotorController::forward() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // 🔧 تطبيق المعايرة اليدوية (Manual Calibration)
    int rightSpeed = (int)(currentSpeed * rightMotorMultiplier);
    int leftSpeed = (int)(currentSpeed * leftMotorMultiplier);
    
    // 🎯 تصحيح ديناميكي (كل 200ms) - إذا مفعّل
    if (dynamicCorrectionEnabled && hallSensors != nullptr && (millis() - lastCorrectionTime) >= 200) {
        long rightPulses = hallSensors->getRightCount();
        long leftPulses = hallSensors->getLeftCount();
        
        // حساب الفرق في النبضات منذ آخر قراءة
        long rightDelta = rightPulses - lastRightPulses;
        long leftDelta = leftPulses - lastLeftPulses;
        long diff = rightDelta - leftDelta;
        
        // تصحيح بسيط (5% كحد أقصى)
        if (abs(diff) > 5) {  // لو الفرق أكبر من 5 نبضات
            int correction = (diff > 0) ? -3 : 3;  // تصحيح 3 نقاط سرعة
            rightSpeed += correction;
            leftSpeed -= correction;
        }
        
        // تحديث القراءة الأخيرة
        lastRightPulses = rightPulses;
        lastLeftPulses = leftPulses;
        lastCorrectionTime = millis();
    }
    
    // 🧭 تطبيق التصحيح الدوري
    applyDriftCorrection(rightSpeed, leftSpeed);
    
    // التأكد من السرعة ضمن النطاق
    rightSpeed = constrain(rightSpeed, MIN_SPEED, MAX_SPEED);
    leftSpeed = constrain(leftSpeed, MIN_SPEED, MAX_SPEED);
    
    digitalWrite(rightDirPin, forwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, rightSpeed);
    digitalWrite(leftDirPin, forwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, leftSpeed);
    
    // 🔍 تشخيص Hall Sensors
    #if DEBUG_MODE
    if (hallSensors != nullptr) {
        Serial.printf("⬆️ FORWARD | Hall: R=%ld L=%ld | Speed: R=%d L=%d | Mult: R=%.2f L=%.2f | Drift: %s\n", 
                     hallSensors->getRightCount(), 
                     hallSensors->getLeftCount(),
                     rightSpeed, leftSpeed,
                     rightMotorMultiplier, leftMotorMultiplier,
                     driftCorrectionActive ? "ON" : "OFF");
    }
    #endif
}

void MotorController::backward() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // 🔧 تطبيق المعايرة اليدوية (Manual Calibration)
    int rightSpeed = (int)(currentSpeed * rightMotorMultiplier);
    int leftSpeed = (int)(currentSpeed * leftMotorMultiplier);
    
    // 🎯 تصحيح ديناميكي (كل 200ms) - إذا مفعّل
    if (dynamicCorrectionEnabled && hallSensors != nullptr && (millis() - lastCorrectionTime) >= 200) {
        long rightPulses = hallSensors->getRightCount();
        long leftPulses = hallSensors->getLeftCount();
        
        // حساب الفرق في النبضات منذ آخر قراءة
        long rightDelta = rightPulses - lastRightPulses;
        long leftDelta = leftPulses - lastLeftPulses;
        long diff = rightDelta - leftDelta;
        
        // تصحيح بسيط (5% كحد أقصى)
        if (abs(diff) > 5) {  // لو الفرق أكبر من 5 نبضات
            int correction = (diff > 0) ? -3 : 3;  // تصحيح 3 نقاط سرعة
            rightSpeed += correction;
            leftSpeed -= correction;
        }
        
        // تحديث القراءة الأخيرة
        lastRightPulses = rightPulses;
        lastLeftPulses = leftPulses;
        lastCorrectionTime = millis();
    }
    
    // 🧭 تطبيق التصحيح الدوري
    applyDriftCorrection(rightSpeed, leftSpeed);
    
    // التأكد من السرعة ضمن النطاق
    rightSpeed = constrain(rightSpeed, MIN_SPEED, MAX_SPEED);
    leftSpeed = constrain(leftSpeed, MIN_SPEED, MAX_SPEED);
    
    digitalWrite(rightDirPin, backwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, rightSpeed);
    digitalWrite(leftDirPin, backwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, leftSpeed);
    
    // 🔍 تشخيص Hall Sensors
    #if DEBUG_MODE
    if (hallSensors != nullptr) {
        Serial.printf("⬇️ BACKWARD | Hall: R=%ld L=%ld | Speed: R=%d L=%d | Mult: R=%.2f L=%.2f | Drift: %s\n", 
                     hallSensors->getRightCount(), 
                     hallSensors->getLeftCount(),
                     rightSpeed, leftSpeed,
                     rightMotorMultiplier, leftMotorMultiplier,
                     driftCorrectionActive ? "ON" : "OFF");
    }
    #endif
}

void MotorController::turnLeft() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // يمين يتحرك أمام، يسار يتحرك خلف
    digitalWrite(rightDirPin, forwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, currentSpeed);
    digitalWrite(leftDirPin, backwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, currentSpeed);
    
    #if DEBUG_MODE
    if (hallSensors != nullptr) {
        Serial.printf("⬅️ LEFT | Hall: R=%ld L=%ld | Speed: %d\n", 
                     hallSensors->getRightCount(), 
                     hallSensors->getLeftCount(),
                     currentSpeed);
    }
    #endif
}

void MotorController::turnRight() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // يمين يتحرك خلف، يسار يتحرك أمام
    digitalWrite(rightDirPin, backwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, currentSpeed);
    digitalWrite(leftDirPin, forwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, currentSpeed);
    
    #if DEBUG_MODE
    if (hallSensors != nullptr) {
        Serial.printf("➡️ RIGHT | Hall: R=%ld L=%ld | Speed: %d\n", 
                     hallSensors->getRightCount(), 
                     hallSensors->getLeftCount(),
                     currentSpeed);
    }
    #endif
}

void MotorController::forwardRight() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // قطري أمامي يمين: محرك يمين بطيء، محرك يسار سريع
    digitalWrite(rightDirPin, forwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, currentSpeed / 3);  // 33% سرعة
    digitalWrite(leftDirPin, forwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, currentSpeed);       // 100% سرعة
    
    #if DEBUG_MODE
    Serial.printf("↗️ Forward-Right - Speed: %d\n", currentSpeed);
    #endif
}

void MotorController::forwardLeft() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // قطري أمامي يسار: محرك يمين سريع، محرك يسار بطيء
    digitalWrite(rightDirPin, forwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, currentSpeed);      // 100% سرعة
    digitalWrite(leftDirPin, forwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, currentSpeed / 3);   // 33% سرعة
    
    #if DEBUG_MODE
    Serial.printf("↖️ Forward-Left - Speed: %d\n", currentSpeed);
    #endif
}

void MotorController::backwardRight() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // قطري خلفي يمين: محرك يمين بطيء، محرك يسار سريع
    digitalWrite(rightDirPin, backwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, currentSpeed / 3);  // 33% سرعة
    digitalWrite(leftDirPin, backwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, currentSpeed);       // 100% سرعة
    
    #if DEBUG_MODE
    Serial.printf("↘️ Backward-Right - Speed: %d\n", currentSpeed);
    #endif
}

void MotorController::backwardLeft() {
    currentlyMoving = true; // 🚦 تتبع الحركة
    
    // قطري خلفي يسار: محرك يمين سريع، محرك يسار بطيء
    digitalWrite(rightDirPin, backwardRightDir);
    ledcWrite(PWM_CHANNEL_RIGHT, currentSpeed);      // 100% سرعة
    digitalWrite(leftDirPin, backwardLeftDir);
    ledcWrite(PWM_CHANNEL_LEFT, currentSpeed / 3);   // 33% سرعة
    
    #if DEBUG_MODE
    Serial.printf("↙️ Backward-Left - Speed: %d\n", currentSpeed);
    #endif
}

void MotorController::stop() {
    ledcWrite(PWM_CHANNEL_RIGHT, 0);
    ledcWrite(PWM_CHANNEL_LEFT, 0);
    
    currentlyMoving = false; // 🚦 تتبع الحركة
    lastStopTime = millis(); // 🕐 وقت التوقف
    
    #if DEBUG_MODE
    Serial.println("⏹️ Stop");
    #endif
}

void MotorController::brake() {
    // قراءة الاتجاه الحالي
    bool currentRightDir = digitalRead(rightDirPin);
    bool currentLeftDir = digitalRead(leftDirPin);
    
    // عكس الاتجاه مؤقتاً (فرملة نشطة)
    digitalWrite(rightDirPin, !currentRightDir);
    digitalWrite(leftDirPin, !currentLeftDir);
    
    // تطبيق قوة الفرملة المحددة من المستخدم
    ledcWrite(PWM_CHANNEL_RIGHT, brakeSpeed);
    ledcWrite(PWM_CHANNEL_LEFT, brakeSpeed);
    
    // فترة الفرملة
    delay(60);  // 60ms فرملة نشطة
    
    // إيقاف تام
    ledcWrite(PWM_CHANNEL_RIGHT, 0);
    ledcWrite(PWM_CHANNEL_LEFT, 0);
    
    #if DEBUG_MODE
    Serial.printf("🛑 Brake (power: %d)\n", brakeSpeed);
    #endif
}

void MotorController::setMotors(int rightSpeed, bool rightDir, int leftSpeed, bool leftDir) {
    digitalWrite(rightDirPin, rightDir ? HIGH : LOW);
    ledcWrite(PWM_CHANNEL_RIGHT, rightSpeed);
    digitalWrite(leftDirPin, leftDir ? HIGH : LOW);
    ledcWrite(PWM_CHANNEL_LEFT, leftSpeed);
}

void MotorController::setDirections(bool fwdRight, bool fwdLeft, bool bwdRight, bool bwdLeft) {
    forwardRightDir = fwdRight;
    forwardLeftDir = fwdLeft;
    backwardRightDir = bwdRight;
    backwardLeftDir = bwdLeft;
    
    #if DEBUG_MODE
    Serial.println("🔧 Motor directions calibrated");
    #endif
}

void MotorController::setHallSensors(HallSensors* sensors) {
    hallSensors = sensors;
}

// ================================================================================================
// 🔧 MANUAL MOTOR CALIBRATION (معايرة يدوية للمحركات)
// ================================================================================================

void MotorController::setRightMultiplier(float multiplier) {
    // التأكد من القيمة ضمن النطاق (0.5 - 1.5)
    rightMotorMultiplier = constrain(multiplier, 0.5, 1.5);
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    Serial.printf("🔧 Right Motor Multiplier: %.3f (%.1f%%)\n", rightMotorMultiplier, rightMotorMultiplier * 100);
    Serial.println("═══════════════════════════════════════");
    #endif
}

void MotorController::setLeftMultiplier(float multiplier) {
    // التأكد من القيمة ضمن النطاق (0.5 - 1.5)
    leftMotorMultiplier = constrain(multiplier, 0.5, 1.5);
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    Serial.printf("🔧 Left Motor Multiplier: %.3f (%.1f%%)\n", leftMotorMultiplier, leftMotorMultiplier * 100);
    Serial.println("═══════════════════════════════════════");
    #endif
}

float MotorController::getRightMultiplier() {
    return rightMotorMultiplier;
}

float MotorController::getLeftMultiplier() {
    return leftMotorMultiplier;
}

void MotorController::saveMotorCalibration() {
    EEPROM.begin(512);  // تفعيل EEPROM
    EEPROM.writeFloat(EEPROM_RIGHT_MULTIPLIER, rightMotorMultiplier);
    EEPROM.writeFloat(EEPROM_LEFT_MULTIPLIER, leftMotorMultiplier);
    EEPROM.commit();
    
    #if DEBUG_MODE
    Serial.println("💾 Motor calibration saved to EEPROM");
    Serial.printf("   Right: %.2f, Left: %.2f\n", rightMotorMultiplier, leftMotorMultiplier);
    #endif
}

void MotorController::loadMotorCalibration() {
    EEPROM.begin(512);  // تفعيل EEPROM
    rightMotorMultiplier = EEPROM.readFloat(EEPROM_RIGHT_MULTIPLIER);
    leftMotorMultiplier = EEPROM.readFloat(EEPROM_LEFT_MULTIPLIER);
    
    // التحقق من صحة القيم (إذا كانت NaN أو خارج النطاق)
    if (isnan(rightMotorMultiplier) || rightMotorMultiplier < 0.5 || rightMotorMultiplier > 1.5) {
        rightMotorMultiplier = DEFAULT_MOTOR_MULTIPLIER;
    }
    
    if (isnan(leftMotorMultiplier) || leftMotorMultiplier < 0.5 || leftMotorMultiplier > 1.5) {
        leftMotorMultiplier = DEFAULT_MOTOR_MULTIPLIER;
    }
    
    #if DEBUG_MODE
    Serial.println("💾 Motor calibration loaded from EEPROM");
    Serial.printf("   Right: %.2f, Left: %.2f\n", rightMotorMultiplier, leftMotorMultiplier);
    #endif
}

void MotorController::resetMotorCalibration() {
    rightMotorMultiplier = DEFAULT_MOTOR_MULTIPLIER;
    leftMotorMultiplier = DEFAULT_MOTOR_MULTIPLIER;
    
    // حفظ القيم الافتراضية
    saveMotorCalibration();
    
    #if DEBUG_MODE
    Serial.println("🔄 Motor calibration reset to default (1.0)");
    #endif
}

// ================================================================================================
// 🧭 PERIODIC DRIFT CORRECTION (تصحيح دوري ذكي للانحراف)
// ================================================================================================

void MotorController::setDriftCorrection(int direction) {
    driftDirection = constrain(direction, 0, 2);  // 0=off, 1=right, 2=left
    
    // إعادة تعيين القيم عند التفعيل/التغيير
    if (driftDirection > 0) {
        lastDriftCorrectionTime = millis();
        driftCorrectionActive = false;
    }
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    if (driftDirection == 0) {
        Serial.println("🧭 Drift Correction: OFF");
    } else if (driftDirection == 1) {
        Serial.println("🧭 Drift Correction: RIGHT");
        Serial.printf("   Interval: %d ms (%.1f sec)\n", driftCorrectionInterval, driftCorrectionInterval/1000.0);
    } else if (driftDirection == 2) {
        Serial.println("🧭 Drift Correction: LEFT");
        Serial.printf("   Interval: %d ms (%.1f sec)\n", driftCorrectionInterval, driftCorrectionInterval/1000.0);
    }
    Serial.println("═══════════════════════════════════════");
    #endif
}

void MotorController::setDriftInterval(int intervalMs) {
    driftCorrectionInterval = constrain(intervalMs, 1000, 10000);  // 1-10 ثواني
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    Serial.printf("🧭 Drift Correction Interval: %d ms (%.1f sec)\n", driftCorrectionInterval, driftCorrectionInterval/1000.0);
    Serial.println("═══════════════════════════════════════");
    #endif
}

int MotorController::getDriftDirection() {
    return driftDirection;
}

int MotorController::getDriftInterval() {
    return driftCorrectionInterval;
}

// ================================================================================================
// 🎯 DYNAMIC CORRECTION CONTROL (التحكم بالتصحيح الديناميكي)
// ================================================================================================

void MotorController::enableDynamicCorrection(bool enable) {
    dynamicCorrectionEnabled = enable;
    
    // إعادة تعيين القيم عند التفعيل
    if (enable && hallSensors != nullptr) {
        lastRightPulses = hallSensors->getRightCount();
        lastLeftPulses = hallSensors->getLeftCount();
        lastCorrectionTime = millis();
    }
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    if (enable) {
        Serial.println("🎯 Dynamic Correction: ON");
    } else {
        Serial.println("🎯 Dynamic Correction: OFF");
    }
    Serial.println("═══════════════════════════════════════");
    #endif
}

bool MotorController::isDynamicCorrectionEnabled() {
    return dynamicCorrectionEnabled;
}

// ================================================================================================
// 📍 PULSE-BASED MOVEMENT (التحريك بالنبضات)
// ================================================================================================

void MotorController::moveByPulses(int pulses, int direction) {
    if (hallSensors == nullptr) {
        #if DEBUG_MODE
        Serial.println("❌ Hall Sensors not initialized!");
        #endif
        return;
    }
    
    // حفظ النبضات الحالية
    startRightPulses = hallSensors->getRightCount();
    startLeftPulses = hallSensors->getLeftCount();
    targetPulses = abs(pulses);
    movementDirection = direction;
    pulseMovementActive = true;
    pausedTraveledPulses = 0;  // إعادة تعيين عند بدء خطوة جديدة
    
    // بدء الحركة حسب الاتجاه
    switch (direction) {
        case 0: // Forward
            forward();
            #if DEBUG_MODE
            Serial.printf("📍 Moving forward: %d pulses\n", targetPulses);
            #endif
            break;
        case 1: // Backward
            backward();
            #if DEBUG_MODE
            Serial.printf("📍 Moving backward: %d pulses\n", targetPulses);
            #endif
            break;
        case 2: // Turn Left
            turnLeft();
            #if DEBUG_MODE
            Serial.printf("📍 Turning left: %d pulses\n", targetPulses);
            #endif
            break;
        case 3: // Turn Right
            turnRight();
            #if DEBUG_MODE
            Serial.printf("📍 Turning right: %d pulses\n", targetPulses);
            #endif
            break;
        default:
            pulseMovementActive = false;
            break;
    }
}

void MotorController::updatePulseMovement() {
    if (!pulseMovementActive || hallSensors == nullptr) {
        return;
    }
    
    // إذا كان المسار موقف مؤقتاً، لا تفعل شيء
    if (pathPaused) {
        return;
    }
    
    // قراءة النبضات الحالية
    long currentRight = hallSensors->getRightCount();
    long currentLeft = hallSensors->getLeftCount();
    
    // حساب المسافة المقطوعة (بالقيمة المطلقة)
    long traveledRight = abs(currentRight - startRightPulses);
    long traveledLeft = abs(currentLeft - startLeftPulses);
    long avgTraveled = (traveledRight + traveledLeft) / 2;
    
    // 🎯 تطبيق التصحيحات المناسبة حسب نوع الحركة
    int rightSpeed = (int)(currentSpeed * rightMotorMultiplier);
    int leftSpeed = (int)(currentSpeed * leftMotorMultiplier);
    
    // لو الحركة أمام أو خلف: تصحيح ديناميكي + دوري
    if (movementDirection == 0 || movementDirection == 1) {
        applyDynamicCorrection(rightSpeed, leftSpeed);
        applyDriftCorrection(rightSpeed, leftSpeed);
    }
    // لو الحركة لف يمين أو يسار: تصحيح اللفّات
    else if (movementDirection == 2 || movementDirection == 3) {
        applyTurnCorrection(rightSpeed, leftSpeed);
    }
    
    // تحديث السرعة على المحركات (للتصحيحات الفورية)
    rightSpeed = constrain(rightSpeed, MIN_SPEED, MAX_SPEED);
    leftSpeed = constrain(leftSpeed, MIN_SPEED, MAX_SPEED);
    ledcWrite(PWM_CHANNEL_RIGHT, rightSpeed);
    ledcWrite(PWM_CHANNEL_LEFT, leftSpeed);
    
    // فحص إذا وصلنا للهدف
    if (avgTraveled >= targetPulses) {
        // استخدام brake أو stop حسب الإعداد
        if (brakeEnabled) {
            brake();
        } else {
            stop();
        }
        pulseMovementActive = false;
        
        #if DEBUG_MODE
        Serial.println("═══════════════════════════════════════");
        Serial.println("✅ Target Reached!");
        Serial.printf("   Target: %ld pulses\n", targetPulses);
        Serial.printf("   Traveled: Right=%ld, Left=%ld, Avg=%ld\n", 
                     traveledRight, traveledLeft, avgTraveled);
        Serial.println("═══════════════════════════════════════");
        #endif
        
        // إذا كان هناك مسار نشط، انتقل للخطوة التالية
        if (pathActive) {
            currentPathStep++;
            
            // فحص إذا انتهى المسار
            if (currentPathStep >= pathQueueSize) {
                // إذا كان التكرار مفعل، اعكس المسار واستمر
                if (pathRepeatEnabled) {
                    #if DEBUG_MODE
                    Serial.println("🔁 PATH COMPLETED - REVERSING FOR REPEAT");
                    #endif
                    reversePathAndTurn();
                } else {
                    pathActive = false;
                    
                    #if DEBUG_MODE
                    Serial.println("🎉🎉🎉 PATH COMPLETED! 🎉🎉🎉");
                    #endif
                }
            } else {
                // انتظار 500ms قبل الخطوة التالية
                delay(500);
                
                // بدء الخطوة التالية
                PathStep step = pathQueue[currentPathStep];
                moveByPulses(step.pulses, step.direction);
                
                #if DEBUG_MODE
                Serial.printf("   ➡️ Step %d/%d: %d pulses, direction %d\n", 
                             currentPathStep + 1, pathQueueSize, step.pulses, step.direction);
                #endif
            }
        }
    }
}

bool MotorController::isMovingByPulses() {
    return pulseMovementActive;
}

// 🚦 هل الروبوت يتحرك (أي نوع حركة)؟
bool MotorController::isMoving() {
    // نعتبر الروبوت يتحرك إذا:
    // 1. currentlyMoving = true (حركة يدوية)
    // 2. pulseMovementActive = true (حركة بالنبضات)
    // 3. pathActive = true (حركة بالمسار)
    return currentlyMoving || pulseMovementActive || pathActive;
}

void MotorController::stopPulseMovement() {
    if (pulseMovementActive) {
        if (brakeEnabled) {
            brake();
        } else {
            stop();
        }
        pulseMovementActive = false;
        
        #if DEBUG_MODE
        Serial.printf("⏹️ Pulse movement stopped manually (brake: %s)\n", brakeEnabled ? "ON" : "OFF");
        #endif
    }
}

// ================================================================================================
// 🗺️ PATH QUEUE SYSTEM (نظام قائمة المسار المتسلسل)
// ================================================================================================

void MotorController::addPathStep(int pulses, int direction) {
    if (pathQueueSize >= 20) {
        #if DEBUG_MODE
        Serial.println("❌ Path queue full! Max 20 steps.");
        #endif
        return;
    }
    
    pathQueue[pathQueueSize].pulses = pulses;
    pathQueue[pathQueueSize].direction = direction;
    pathQueueSize++;
    
    #if DEBUG_MODE
    Serial.printf("➕ Added step %d: %d pulses, direction %d\n", pathQueueSize, pulses, direction);
    #endif
}

void MotorController::clearPath() {
    pathQueueSize = 0;
    currentPathStep = 0;
    pathActive = false;
    
    #if DEBUG_MODE
    Serial.println("🗑️ Path cleared");
    #endif
}

void MotorController::startPath() {
    if (pathQueueSize == 0) {
        #if DEBUG_MODE
        Serial.println("❌ Path is empty!");
        #endif
        return;
    }
    
    currentPathStep = 0;
    pathActive = true;
    
    // بدء الخطوة الأولى
    PathStep step = pathQueue[currentPathStep];
    moveByPulses(step.pulses, step.direction);
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    Serial.printf("🗺️ PATH STARTED - %d steps\n", pathQueueSize);
    Serial.printf("   Step 1/%d: %d pulses, direction %d\n", pathQueueSize, step.pulses, step.direction);
    Serial.println("═══════════════════════════════════════");
    #endif
}

void MotorController::stopPath() {
    pathActive = false;
    pathRepeatEnabled = false;  // إيقاف التكرار
    pathPaused = false;         // مسح حالة pause
    pulseMovementActive = false; // إيقاف الحركة النشطة
    
    // إيقاف المحركات حسب الإعداد
    if (brakeEnabled) {
        brake();
    } else {
        stop();
    }
    
    #if DEBUG_MODE
    Serial.printf("⏹️ Path STOPPED completely (brake: %s)\n", brakeEnabled ? "ON" : "OFF");
    #endif
}

bool MotorController::isPathActive() {
    return pathActive;
}

int MotorController::getPathStepsCount() {
    return pathQueueSize - currentPathStep;
}

// ================================================================================================
// 🔁 PATH REPEAT SYSTEM (نظام تكرار المسار)
// ================================================================================================

void MotorController::setPathRepeat(bool enable) {
    pathRepeatEnabled = enable;
    
    if (enable && pathQueueSize > 0) {
        // حفظ المسار الأصلي
        for (int i = 0; i < pathQueueSize; i++) {
            originalPath[i] = pathQueue[i];
        }
        originalPathSize = pathQueueSize;
        isReversing = false;
        
        #if DEBUG_MODE
        Serial.println("🔁 Path repeat ENABLED");
        Serial.printf("   Original path saved: %d steps\n", originalPathSize);
        #endif
    } else {
        #if DEBUG_MODE
        Serial.println("🔁 Path repeat DISABLED");
        #endif
    }
}

bool MotorController::isPathRepeating() {
    return pathRepeatEnabled;
}

int MotorController::reverseDirection(int dir) {
    // عكس الاتجاه: 0↔1 (forward↔backward), 2↔3 (left↔right)
    switch(dir) {
        case 0: return 1;  // forward → backward
        case 1: return 0;  // backward → forward
        case 2: return 3;  // left → right
        case 3: return 2;  // right → left
        default: return dir;
    }
}

void MotorController::reversePathAndTurn() {
    if (originalPathSize == 0) {
        #if DEBUG_MODE
        Serial.println("❌ No original path to reverse!");
        #endif
        pathActive = false;
        return;
    }
    
    // مسح المسار الحالي
    pathQueueSize = 0;
    currentPathStep = 0;
    
    // إضافة لفة 180 درجة (26 نبضة = 180 درجة)
    addPathStep(26, 2);
    
    // إضافة نفس المسار الأصلي (بدون عكس!)
    for (int i = 0; i < originalPathSize; i++) {
        PathStep original = originalPath[i];
        addPathStep(original.pulses, original.direction);
    }
    
    // بدء تنفيذ المسار
    currentPathStep = 0;
    
    #if DEBUG_MODE
    Serial.println("═══════════════════════════════════════");
    Serial.println("🔄 PATH REPEAT - TURNING 180° AND REPEATING!");
    Serial.printf("   Added 180° turn + %d original steps\n", originalPathSize);
    Serial.println("═══════════════════════════════════════");
    #endif
    
    // بدء أول خطوة (اللفة)
    if (pathQueueSize > 0) {
        PathStep step = pathQueue[0];
        moveByPulses(step.pulses, step.direction);
        
        #if DEBUG_MODE
        Serial.printf("   ➡️ Step 1/%d: 180° turn\n", pathQueueSize);
        #endif
    }
}

// ================================================================================================
// ⏸️ PATH PAUSE/RESUME SYSTEM (نظام الإيقاف المؤقت)
// ================================================================================================

void MotorController::pausePath() {
    if (pathActive && !pathPaused && hallSensors != nullptr) {
        pathPaused = true;
        
        // حساب النبضات المقطوعة قبل الإيقاف
        long currentRight = hallSensors->getRightCount();
        long currentLeft = hallSensors->getLeftCount();
        long traveledRight = abs(currentRight - startRightPulses);
        long traveledLeft = abs(currentLeft - startLeftPulses);
        pausedTraveledPulses = (traveledRight + traveledLeft) / 2;
        
        // إيقاف فوري حسب الإعداد
        if (brakeEnabled) {
            brake();
        } else {
            stop();
        }
        
        #if DEBUG_MODE
        Serial.println("⏸️ Path PAUSED");
        Serial.printf("   Current step: %d/%d\n", currentPathStep + 1, pathQueueSize);
        Serial.printf("   Traveled: %ld pulses, Remaining: %ld pulses\n", 
                     pausedTraveledPulses, targetPulses - pausedTraveledPulses);
        #endif
    }
}

void MotorController::resumePath() {
    if (pathActive && pathPaused) {
        pathPaused = false;
        
        // استئناف الخطوة الحالية
        if (currentPathStep < pathQueueSize && hallSensors != nullptr) {
            PathStep step = pathQueue[currentPathStep];
            
            // حساب النبضات المتبقية فقط
            long remainingPulses = step.pulses - pausedTraveledPulses;
            
            // إذا كان باقي نبضات، نكمل
            if (remainingPulses > 0) {
                // إعادة تعيين نقطة البداية للموقع الحالي
                startRightPulses = hallSensors->getRightCount();
                startLeftPulses = hallSensors->getLeftCount();
                
                // تحديث الهدف للنبضات المتبقية فقط
                targetPulses = remainingPulses;
                
                // تنفيذ الحركة حسب الاتجاه
                switch(step.direction) {
                    case 0: forward(); break;
                    case 1: backward(); break;
                    case 2: turnLeft(); break;
                    case 3: turnRight(); break;
                }
                
                pulseMovementActive = true;
                
                #if DEBUG_MODE
                Serial.println("▶️ Path RESUMED");
                Serial.printf("   Continuing step: %d/%d (remaining: %ld pulses, direction %d)\n", 
                             currentPathStep + 1, pathQueueSize, remainingPulses, step.direction);
                #endif
            } else {
                // إذا خلصت الخطوة، انتقل للخطوة التالية
                #if DEBUG_MODE
                Serial.println("▶️ Current step completed, moving to next");
                #endif
                currentPathStep++;
                pausedTraveledPulses = 0;
                
                if (currentPathStep < pathQueueSize) {
                    delay(500);
                    PathStep nextStep = pathQueue[currentPathStep];
                    moveByPulses(nextStep.pulses, nextStep.direction);
                }
            }
        }
    }
}

bool MotorController::isPathPaused() {
    return pathPaused;
}

// ================================================================================================
// 🎯 DYNAMIC CORRECTION HELPER (مساعد التصحيح التلقائي)
// ================================================================================================

void MotorController::applyDynamicCorrection(int &rightSpeed, int &leftSpeed) {
    // 🎯 تصحيح ديناميكي قوي - يمنع التراكم التدريجي للانحراف
    if (hallSensors == nullptr) {
        return;
    }
    
    // فحص سريع كل 50ms (بدل 200ms - أسرع 4 مرات!)
    if ((millis() - lastCorrectionTime) < 50) {
        return;
    }
    
    long rightPulses = hallSensors->getRightCount();
    long leftPulses = hallSensors->getLeftCount();
    
    // حساب الفرق في النبضات منذ آخر قراءة
    long rightDelta = rightPulses - lastRightPulses;
    long leftDelta = leftPulses - lastLeftPulses;
    long diff = rightDelta - leftDelta;
    
    // تصحيح قوي وفوري - حتى عند فرق نبضة واحدة!
    if (abs(diff) >= 1) {  // تصحيح فوري عند أي فرق (بدل 5)
        // قوة التصحيح تعتمد على حجم الفرق
        int correction = 0;
        
        if (abs(diff) >= 3) {
            correction = 20;  // فرق كبير = تصحيح قوي جداً
        } else if (abs(diff) == 2) {
            correction = 15;  // فرق متوسط = تصحيح قوي
        } else {
            correction = 10;  // فرق نبضة واحدة = تصحيح معتدل
        }
        
        // تطبيق التصحيح
        if (diff > 0) {
            // اليمين أسرع
            rightSpeed -= correction;
            leftSpeed += correction;
        } else {
            // اليسار أسرع
            rightSpeed += correction;
            leftSpeed -= correction;
        }
        
        // تطبيق السرعة المعدّلة فوراً
        ledcWrite(PWM_CHANNEL_RIGHT, constrain(rightSpeed, 0, 255));
        ledcWrite(PWM_CHANNEL_LEFT, constrain(leftSpeed, 0, 255));
        
        #if DEBUG_MODE
        Serial.printf("🎯 STRONG Dynamic correction: diff=%ld, correction=%d, R=%d, L=%d\n", 
                     diff, correction, rightSpeed, leftSpeed);
        #endif
    }
    
    // تحديث القراءة الأخيرة
    lastRightPulses = rightPulses;
    lastLeftPulses = leftPulses;
    lastCorrectionTime = millis();
}

void MotorController::applyDriftCorrection(int &rightSpeed, int &leftSpeed) {
    // 🧭 تصحيح دوري ذكي للانحراف (مبني على الوقت)
    if (driftDirection > 0) {
        unsigned long currentTime = millis();
        
        // هل حان وقت التصحيح؟ (كل driftCorrectionInterval ميلي ثانية)
        if (!driftCorrectionActive && (currentTime - lastDriftCorrectionTime) >= driftCorrectionInterval) {
            driftCorrectionActive = true;
            driftCorrectionStartTime = currentTime;
            lastDriftCorrectionTime = currentTime;
            
            #if DEBUG_MODE
            Serial.println("🧭 Drift correction activated!");
            #endif
        }
        
        // تطبيق التصحيح لمدة ثانية
        if (driftCorrectionActive) {
            if ((currentTime - driftCorrectionStartTime) <= 1000) {
                // تصحيح +1/-1 حسب اتجاه الانحراف
                if (driftDirection == 1) {  // انحراف يمين
                    rightSpeed += 1;
                    leftSpeed -= 1;
                } else if (driftDirection == 2) {  // انحراف يسار
                    rightSpeed -= 1;
                    leftSpeed += 1;
                }
            } else {
                // انتهى التصحيح
                driftCorrectionActive = false;
            }
        }
    }
}

void MotorController::applyTurnCorrection(int &rightSpeed, int &leftSpeed) {
    // 🔄 تصحيح دقيق للفّات - يضمن تساوي النبضات بين المحركين
    if (hallSensors == nullptr) {
        return;
    }
    
    // قراءة النبضات الحالية (بالقيمة المطلقة)
    long currentRight = abs(hallSensors->getRightCount());
    long currentLeft = abs(hallSensors->getLeftCount());
    
    // حساب الفرق بين المحركين منذ بداية الحركة
    long rightTraveled = abs(currentRight - abs(startRightPulses));
    long leftTraveled = abs(currentLeft - abs(startLeftPulses));
    long diff = rightTraveled - leftTraveled;
    
    // تصحيح فوري إذا كان الفرق أكبر من نبضتين
    if (abs(diff) > 2) {
        // المحرك الأسرع يبطّئ، والأبطأ يسرّع
        int correction = 5;  // قوة التصحيح
        
        if (diff > 0) {
            // اليمين أسرع من اليسار
            rightSpeed -= correction;
            leftSpeed += correction;
        } else {
            // اليسار أسرع من اليمين
            rightSpeed += correction;
            leftSpeed -= correction;
        }
        
        #if DEBUG_MODE
        Serial.printf("🔄 Turn correction: R=%ld, L=%ld, diff=%ld, correction=%d\n", 
                     rightTraveled, leftTraveled, diff, correction);
        #endif
    }
}

// ================================================================================================
// 🛑 BRAKE CONTROL (التحكم في الفرملة النشطة)
// ================================================================================================

void MotorController::enableBrake(bool enable) {
    brakeEnabled = enable;
    
    #if DEBUG_MODE
    Serial.printf("🛑 Brake %s\n", enable ? "ENABLED" : "DISABLED");
    #endif
}

bool MotorController::isBrakeEnabled() {
    return brakeEnabled;
}

void MotorController::setBrakePower(int power) {
    // تحديد النطاق (0-255)
    brakeSpeed = constrain(power, 0, 255);
    
    #if DEBUG_MODE
    Serial.printf("🛑 Brake power set to: %d\n", brakeSpeed);
    #endif
}

int MotorController::getBrakePower() {
    return brakeSpeed;
}

