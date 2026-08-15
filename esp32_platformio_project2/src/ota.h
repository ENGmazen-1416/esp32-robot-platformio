#ifndef OTA_H
#define OTA_H

#include <Arduino.h>
#include <Update.h>
#include <WiFi.h>
#include <WebServer.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLECharacteristic.h>
#include <BLE2902.h>

// ================================================================================================
// 🔄 OTA UPDATE MODULE (BLE + WiFi)
// ================================================================================================

class OTAManager {
private:
    // WiFi OTA
    WebServer* otaServer;
    bool wifiOTAActive;
    unsigned long otaStartTime;
    const unsigned long OTA_TIMEOUT = 600000; // 10 دقائق timeout
    
    // BLE OTA
    BLECharacteristic* otaDataChar;
    BLECharacteristic* otaControlChar;
    bool bleOTAInProgress;
    size_t otaReceivedBytes;
    size_t otaTotalBytes;
    
public:
    OTAManager();
    
    void begin();
    void setupBLEOTA(BLEServer* pServer);
    
    // WiFi OTA
    void startWiFiOTA();
    void stopWiFiOTA();
    void handleWiFiOTA();
    bool isWiFiOTAActive();
    bool checkOTATimeout(); // التحقق من انتهاء المهلة
    
    // BLE OTA
    void handleBLEOTAData(String data);
    void handleBLEOTAControl(String cmd);
    bool isBLEOTAInProgress();
    
private:
    void setupWiFiOTAServer();
};

extern OTAManager ota;

#endif

