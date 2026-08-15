#ifndef RF_REMOTE_H
#define RF_REMOTE_H

#include <Arduino.h>
#include <RCSwitch.h>
#include <EEPROM.h>
#include "config.h"

class RFRemoteManager {
public:
    RFRemoteManager();
    
    // التهيئة
    void begin();
    
    // التحديث (استدعاء في loop)
    void update();
    
    // معالجة الأكواد المستلمة
    bool processReceivedCode(unsigned long code);
    
    // التعليم
    void startLearning(int remoteNumber);  // 1 or 2
    void clearRemote(int remoteNumber);
    void showRemoteCodes(int remoteNumber);
    
    // الحالة
    bool isLearning() { return learningMode; }
    
private:
    RCSwitch mySwitch;
    
    // حالة التعليم
    bool learningMode;
    int learningRemoteNumber;
    int learningStep;
    unsigned long learningStartTime;  // وقت آخر زر (15 ثانية لكل زر)
    unsigned long lastLearnTime;      // منع الضغطات السريعة
    
    // نظام الـ timeout (للإيقاف التلقائي)
    unsigned long lastRfCommandTime;
    bool isRfMoving;
    
    // أكواد الريموت 1
    unsigned long remote1Forward;
    unsigned long remote1Backward;
    unsigned long remote1Left;
    unsigned long remote1Right;
    unsigned long remote1ForwardRight;
    unsigned long remote1ForwardLeft;
    unsigned long remote1BackwardRight;
    unsigned long remote1BackwardLeft;
    
    // أكواد الريموت 2
    unsigned long remote2Forward;
    unsigned long remote2Backward;
    unsigned long remote2Left;
    unsigned long remote2Right;
    unsigned long remote2ForwardRight;
    unsigned long remote2ForwardLeft;
    unsigned long remote2BackwardRight;
    unsigned long remote2BackwardLeft;
    
    // وظائف داخلية
    void loadFromEEPROM();
    void saveToEEPROM(int remoteNumber);
    void learnRemoteCode(unsigned long code);
    bool checkCode(unsigned long code);
    
    // قراءة/كتابة EEPROM
    void writeULongToEEPROM(int address, unsigned long value);
    unsigned long readULongFromEEPROM(int address);
};

#endif

