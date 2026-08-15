#include "rf_remote.h"
#include "motors.h"

// مرجع خارجي لـ MotorController
extern MotorController motors;

RFRemoteManager::RFRemoteManager() {
    learningMode = false;
    learningRemoteNumber = 0;
    learningStep = 0;
    learningStartTime = 0;
    lastLearnTime = 0;
    
    // تهيئة نظام الـ timeout
    lastRfCommandTime = 0;
    isRfMoving = false;
    
    // تهيئة جميع الأكواد بـ 0
    remote1Forward = remote1Backward = remote1Left = remote1Right = 0;
    remote1ForwardRight = remote1ForwardLeft = remote1BackwardRight = remote1BackwardLeft = 0;
    
    remote2Forward = remote2Backward = remote2Left = remote2Right = 0;
    remote2ForwardRight = remote2ForwardLeft = remote2BackwardRight = remote2BackwardLeft = 0;
}

void RFRemoteManager::begin() {
    mySwitch.enableReceive(RF_RECEIVER_PIN);
    
    // تهيئة EEPROM
    EEPROM.begin(512);
    
    // تحميل الأكواد المحفوظة
    loadFromEEPROM();
    
    #if DEBUG_MODE
    Serial.println("📡 RF Remote Manager initialized");
    #endif
}

void RFRemoteManager::update() {
    // التحقق من استلام كود
    if (mySwitch.available()) {
        unsigned long code = mySwitch.getReceivedValue();
        
        if (code != 0) {
            #if DEBUG_MODE
            Serial.printf("📡 RF Code received: %lu\n", code);
            #endif
            
            // وضع التعليم
            if (learningMode) {
                learnRemoteCode(code);
            }
            // وضع التشغيل العادي
            else {
                processReceivedCode(code);
            }
        }
        
        mySwitch.resetAvailable();
    }
    
    // ⏱️ فحص الـ timeout: إذا ما جاءت إشارة خلال 300ms → إيقاف تلقائي
    if (isRfMoving && (millis() - lastRfCommandTime > 300)) {
        motors.stop();
        isRfMoving = false;
        
        #if DEBUG_MODE
        Serial.println("⏹️ RF timeout - Motors stopped");
        #endif
    }
    
    // التحقق من انتهاء مهلة التعليم (15 ثانية لكل زر)
    if (learningMode && (millis() - learningStartTime > RF_LEARNING_TIMEOUT)) {
        #if DEBUG_MODE
        Serial.println("⏱️ Learning timeout! Cancelling...");
        #endif
        learningMode = false;
    }
}

bool RFRemoteManager::processReceivedCode(unsigned long code) {
    bool commandFound = false;
    
    // التحقق من الريموت 1
    if (code == remote1Forward) { motors.forward(); commandFound = true; }
    else if (code == remote1Backward) { motors.backward(); commandFound = true; }
    else if (code == remote1Left) { motors.turnLeft(); commandFound = true; }
    else if (code == remote1Right) { motors.turnRight(); commandFound = true; }
    else if (code == remote1ForwardRight) { motors.forwardRight(); commandFound = true; }
    else if (code == remote1ForwardLeft) { motors.forwardLeft(); commandFound = true; }
    else if (code == remote1BackwardRight) { motors.backwardRight(); commandFound = true; }
    else if (code == remote1BackwardLeft) { motors.backwardLeft(); commandFound = true; }
    
    // التحقق من الريموت 2
    else if (code == remote2Forward) { motors.forward(); commandFound = true; }
    else if (code == remote2Backward) { motors.backward(); commandFound = true; }
    else if (code == remote2Left) { motors.turnLeft(); commandFound = true; }
    else if (code == remote2Right) { motors.turnRight(); commandFound = true; }
    else if (code == remote2ForwardRight) { motors.forwardRight(); commandFound = true; }
    else if (code == remote2ForwardLeft) { motors.forwardLeft(); commandFound = true; }
    else if (code == remote2BackwardRight) { motors.backwardRight(); commandFound = true; }
    else if (code == remote2BackwardLeft) { motors.backwardLeft(); commandFound = true; }
    
    // تحديث حالة الحركة والوقت
    if (commandFound) {
        lastRfCommandTime = millis();
        isRfMoving = true;
    }
    
    return commandFound;
}

void RFRemoteManager::startLearning(int remoteNumber) {
    if (remoteNumber < 1 || remoteNumber > 2) {
        #if DEBUG_MODE
        Serial.println("❌ Invalid remote number!");
        #endif
        return;
    }
    
    learningMode = true;
    learningRemoteNumber = remoteNumber;
    learningStep = 0;
    learningStartTime = millis();  // وقت بداية التعليم
    lastLearnTime = millis();
    
    // مسح الأكواد القديمة
    clearRemote(remoteNumber);
    
    #if DEBUG_MODE
    Serial.printf("📚 Learning mode started for Remote %d\n", remoteNumber);
    Serial.println("🎯 Press FORWARD button (you have 15 seconds)");
    #endif
}

void RFRemoteManager::learnRemoteCode(unsigned long code) {
    // تجنب الضغطات المتكررة (800ms)
    if (millis() - lastLearnTime < RF_DEBOUNCE_TIME) {
        return;
    }
    
    // ✅ فحص عدم التكرار - تأكد أن الكود الجديد لم يُستخدم من قبل
    if (code == remote1Forward || code == remote1Backward || code == remote1Left || code == remote1Right ||
        code == remote1ForwardRight || code == remote1ForwardLeft || code == remote1BackwardRight || code == remote1BackwardLeft ||
        code == remote2Forward || code == remote2Backward || code == remote2Left || code == remote2Right ||
        code == remote2ForwardRight || code == remote2ForwardLeft || code == remote2BackwardRight || code == remote2BackwardLeft) {
        
        #if DEBUG_MODE
        Serial.println("❌ ERROR: This button is already assigned!");
        Serial.printf("❌ Code %lu is already used\n", code);
        Serial.println("🔄 Please press a DIFFERENT button");
        Serial.printf("🔄 Current step: %d/8 for Remote %d\n", learningStep + 1, learningRemoteNumber);
        #endif
        return; // لا تتقدم في الخطوة
    }
    
    // حفظ الكود حسب الخطوة (الترتيب: أمام، خلف، يمين، يسار)
    if (learningRemoteNumber == 1) {
        switch (learningStep) {
            case 0: 
                remote1Forward = code;
                #if DEBUG_MODE
                Serial.printf("🎯 1/8 REMOTE 1 FORWARD learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press BACKWARD button (you have 15 seconds)");
                #endif
                break;
            case 1: 
                remote1Backward = code;
                #if DEBUG_MODE
                Serial.printf("🎯 2/8 REMOTE 1 BACKWARD learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press RIGHT button (you have 15 seconds)");
                #endif
                break;
            case 2: 
                remote1Right = code;
                #if DEBUG_MODE
                Serial.printf("🎯 3/8 REMOTE 1 RIGHT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press LEFT button (you have 15 seconds)");
                #endif
                break;
            case 3: 
                remote1Left = code;
                #if DEBUG_MODE
                Serial.printf("🎯 4/8 REMOTE 1 LEFT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press FORWARD-RIGHT button (you have 15 seconds)");
                #endif
                break;
            case 4:
                remote1ForwardRight = code;
                #if DEBUG_MODE
                Serial.printf("🎯 5/8 REMOTE 1 FORWARD-RIGHT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press FORWARD-LEFT button (you have 15 seconds)");
                #endif
                break;
            case 5:
                remote1ForwardLeft = code;
                #if DEBUG_MODE
                Serial.printf("🎯 6/8 REMOTE 1 FORWARD-LEFT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press BACKWARD-RIGHT button (you have 15 seconds)");
                #endif
                break;
            case 6:
                remote1BackwardRight = code;
                #if DEBUG_MODE
                Serial.printf("🎯 7/8 REMOTE 1 BACKWARD-RIGHT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press BACKWARD-LEFT button (you have 15 seconds)");
                #endif
                break;
            case 7:
                remote1BackwardLeft = code;
                #if DEBUG_MODE
                Serial.printf("🎯 8/8 REMOTE 1 BACKWARD-LEFT learned ✅ (Code: %lu)\n", code);
                Serial.println("🎉🎉🎉 REMOTE 1 CONFIGURED SUCCESSFULLY! 🎉🎉🎉");
                Serial.println("📋 Remote 1 Button Summary:");
                Serial.printf("   ⬆️  Forward: %lu\n", remote1Forward);
                Serial.printf("   ⬇️  Backward: %lu\n", remote1Backward);
                Serial.printf("   ➡️  Right: %lu\n", remote1Right);
                Serial.printf("   ⬅️  Left: %lu\n", remote1Left);
                Serial.printf("   ↗️  Forward-Right: %lu\n", remote1ForwardRight);
                Serial.printf("   ↖️  Forward-Left: %lu\n", remote1ForwardLeft);
                Serial.printf("   ↘️  Backward-Right: %lu\n", remote1BackwardRight);
                Serial.printf("   ↙️  Backward-Left: %lu\n", remote1BackwardLeft);
                #endif
                break;
        }
    } else {
        switch (learningStep) {
            case 0: 
                remote2Forward = code;
                #if DEBUG_MODE
                Serial.printf("🎯 1/8 REMOTE 2 FORWARD learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press BACKWARD button (you have 15 seconds)");
                #endif
                break;
            case 1: 
                remote2Backward = code;
                #if DEBUG_MODE
                Serial.printf("🎯 2/8 REMOTE 2 BACKWARD learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press RIGHT button (you have 15 seconds)");
                #endif
                break;
            case 2: 
                remote2Right = code;
                #if DEBUG_MODE
                Serial.printf("🎯 3/8 REMOTE 2 RIGHT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press LEFT button (you have 15 seconds)");
                #endif
                break;
            case 3: 
                remote2Left = code;
                #if DEBUG_MODE
                Serial.printf("🎯 4/8 REMOTE 2 LEFT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press FORWARD-RIGHT button (you have 15 seconds)");
                #endif
                break;
            case 4:
                remote2ForwardRight = code;
                #if DEBUG_MODE
                Serial.printf("🎯 5/8 REMOTE 2 FORWARD-RIGHT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press FORWARD-LEFT button (you have 15 seconds)");
                #endif
                break;
            case 5:
                remote2ForwardLeft = code;
                #if DEBUG_MODE
                Serial.printf("🎯 6/8 REMOTE 2 FORWARD-LEFT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press BACKWARD-RIGHT button (you have 15 seconds)");
                #endif
                break;
            case 6:
                remote2BackwardRight = code;
                #if DEBUG_MODE
                Serial.printf("🎯 7/8 REMOTE 2 BACKWARD-RIGHT learned ✅ (Code: %lu)\n", code);
                Serial.println("👆 Now press BACKWARD-LEFT button (you have 15 seconds)");
                #endif
                break;
            case 7:
                remote2BackwardLeft = code;
                #if DEBUG_MODE
                Serial.printf("🎯 8/8 REMOTE 2 BACKWARD-LEFT learned ✅ (Code: %lu)\n", code);
                Serial.println("🎉🎉🎉 REMOTE 2 CONFIGURED SUCCESSFULLY! 🎉🎉🎉");
                Serial.println("📋 Remote 2 Button Summary:");
                Serial.printf("   ⬆️  Forward: %lu\n", remote2Forward);
                Serial.printf("   ⬇️  Backward: %lu\n", remote2Backward);
                Serial.printf("   ➡️  Right: %lu\n", remote2Right);
                Serial.printf("   ⬅️  Left: %lu\n", remote2Left);
                Serial.printf("   ↗️  Forward-Right: %lu\n", remote2ForwardRight);
                Serial.printf("   ↖️  Forward-Left: %lu\n", remote2ForwardLeft);
                Serial.printf("   ↘️  Backward-Right: %lu\n", remote2BackwardRight);
                Serial.printf("   ↙️  Backward-Left: %lu\n", remote2BackwardLeft);
                #endif
                break;
        }
    }
    
    learningStep++;
    lastLearnTime = millis();
    learningStartTime = millis(); // ✅ إعطاء 15 ثانية إضافية لكل زر
    
    // انتهى التعليم
    if (learningStep >= 8) {
        saveToEEPROM(learningRemoteNumber);
        learningMode = false;
        
        #if DEBUG_MODE
        Serial.printf("✅ Remote %d saved to EEPROM!\n", learningRemoteNumber);
        #endif
    }
}

void RFRemoteManager::clearRemote(int remoteNumber) {
    if (remoteNumber == 1) {
        remote1Forward = remote1Backward = remote1Left = remote1Right = 0;
        remote1ForwardRight = remote1ForwardLeft = remote1BackwardRight = remote1BackwardLeft = 0;
        saveToEEPROM(1);
    } else if (remoteNumber == 2) {
        remote2Forward = remote2Backward = remote2Left = remote2Right = 0;
        remote2ForwardRight = remote2ForwardLeft = remote2BackwardRight = remote2BackwardLeft = 0;
        saveToEEPROM(2);
    }
    
    #if DEBUG_MODE
    Serial.printf("🗑️ Remote %d cleared\n", remoteNumber);
    #endif
}

void RFRemoteManager::showRemoteCodes(int remoteNumber) {
    #if DEBUG_MODE
    Serial.printf("\n📋 Remote %d Codes:\n", remoteNumber);
    
    if (remoteNumber == 1) {
        Serial.printf("  Forward: %lu\n", remote1Forward);
        Serial.printf("  Backward: %lu\n", remote1Backward);
        Serial.printf("  Left: %lu\n", remote1Left);
        Serial.printf("  Right: %lu\n", remote1Right);
        Serial.printf("  Forward-Right: %lu\n", remote1ForwardRight);
        Serial.printf("  Forward-Left: %lu\n", remote1ForwardLeft);
        Serial.printf("  Backward-Right: %lu\n", remote1BackwardRight);
        Serial.printf("  Backward-Left: %lu\n", remote1BackwardLeft);
    } else if (remoteNumber == 2) {
        Serial.printf("  Forward: %lu\n", remote2Forward);
        Serial.printf("  Backward: %lu\n", remote2Backward);
        Serial.printf("  Left: %lu\n", remote2Left);
        Serial.printf("  Right: %lu\n", remote2Right);
        Serial.printf("  Forward-Right: %lu\n", remote2ForwardRight);
        Serial.printf("  Forward-Left: %lu\n", remote2ForwardLeft);
        Serial.printf("  Backward-Right: %lu\n", remote2BackwardRight);
        Serial.printf("  Backward-Left: %lu\n", remote2BackwardLeft);
    }
    Serial.println();
    #endif
}

void RFRemoteManager::loadFromEEPROM() {
    // تحميل الريموت 1
    remote1Forward = readULongFromEEPROM(EEPROM_REMOTE1_FORWARD);
    remote1Backward = readULongFromEEPROM(EEPROM_REMOTE1_BACKWARD);
    remote1Left = readULongFromEEPROM(EEPROM_REMOTE1_LEFT);
    remote1Right = readULongFromEEPROM(EEPROM_REMOTE1_RIGHT);
    remote1ForwardRight = readULongFromEEPROM(EEPROM_REMOTE1_FORWARD_RIGHT);
    remote1ForwardLeft = readULongFromEEPROM(EEPROM_REMOTE1_FORWARD_LEFT);
    remote1BackwardRight = readULongFromEEPROM(EEPROM_REMOTE1_BACKWARD_RIGHT);
    remote1BackwardLeft = readULongFromEEPROM(EEPROM_REMOTE1_BACKWARD_LEFT);
    
    // تحميل الريموت 2
    remote2Forward = readULongFromEEPROM(EEPROM_REMOTE2_FORWARD);
    remote2Backward = readULongFromEEPROM(EEPROM_REMOTE2_BACKWARD);
    remote2Left = readULongFromEEPROM(EEPROM_REMOTE2_LEFT);
    remote2Right = readULongFromEEPROM(EEPROM_REMOTE2_RIGHT);
    remote2ForwardRight = readULongFromEEPROM(EEPROM_REMOTE2_FORWARD_RIGHT);
    remote2ForwardLeft = readULongFromEEPROM(EEPROM_REMOTE2_FORWARD_LEFT);
    remote2BackwardRight = readULongFromEEPROM(EEPROM_REMOTE2_BACKWARD_RIGHT);
    remote2BackwardLeft = readULongFromEEPROM(EEPROM_REMOTE2_BACKWARD_LEFT);
    
    #if DEBUG_MODE
    Serial.println("💾 Remote codes loaded from EEPROM");
    #endif
}

void RFRemoteManager::saveToEEPROM(int remoteNumber) {
    if (remoteNumber == 1) {
        writeULongToEEPROM(EEPROM_REMOTE1_FORWARD, remote1Forward);
        writeULongToEEPROM(EEPROM_REMOTE1_BACKWARD, remote1Backward);
        writeULongToEEPROM(EEPROM_REMOTE1_LEFT, remote1Left);
        writeULongToEEPROM(EEPROM_REMOTE1_RIGHT, remote1Right);
        writeULongToEEPROM(EEPROM_REMOTE1_FORWARD_RIGHT, remote1ForwardRight);
        writeULongToEEPROM(EEPROM_REMOTE1_FORWARD_LEFT, remote1ForwardLeft);
        writeULongToEEPROM(EEPROM_REMOTE1_BACKWARD_RIGHT, remote1BackwardRight);
        writeULongToEEPROM(EEPROM_REMOTE1_BACKWARD_LEFT, remote1BackwardLeft);
    } else if (remoteNumber == 2) {
        writeULongToEEPROM(EEPROM_REMOTE2_FORWARD, remote2Forward);
        writeULongToEEPROM(EEPROM_REMOTE2_BACKWARD, remote2Backward);
        writeULongToEEPROM(EEPROM_REMOTE2_LEFT, remote2Left);
        writeULongToEEPROM(EEPROM_REMOTE2_RIGHT, remote2Right);
        writeULongToEEPROM(EEPROM_REMOTE2_FORWARD_RIGHT, remote2ForwardRight);
        writeULongToEEPROM(EEPROM_REMOTE2_FORWARD_LEFT, remote2ForwardLeft);
        writeULongToEEPROM(EEPROM_REMOTE2_BACKWARD_RIGHT, remote2BackwardRight);
        writeULongToEEPROM(EEPROM_REMOTE2_BACKWARD_LEFT, remote2BackwardLeft);
    }
    
    EEPROM.commit();
    
    #if DEBUG_MODE
    Serial.printf("💾 Remote %d codes saved to EEPROM\n", remoteNumber);
    #endif
}

void RFRemoteManager::writeULongToEEPROM(int address, unsigned long value) {
    EEPROM.write(address, (value >> 24) & 0xFF);
    EEPROM.write(address + 1, (value >> 16) & 0xFF);
    EEPROM.write(address + 2, (value >> 8) & 0xFF);
    EEPROM.write(address + 3, value & 0xFF);
}

unsigned long RFRemoteManager::readULongFromEEPROM(int address) {
    unsigned long value = 0;
    value |= (unsigned long)EEPROM.read(address) << 24;
    value |= (unsigned long)EEPROM.read(address + 1) << 16;
    value |= (unsigned long)EEPROM.read(address + 2) << 8;
    value |= (unsigned long)EEPROM.read(address + 3);
    return value;
}

