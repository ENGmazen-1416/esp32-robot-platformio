#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ================================================================================================
// 📶 BLUETOOTH MODULE - MULTIPLE CONNECTIONS SUPPORT
// ================================================================================================

class BluetoothManager {
private:
    BLEServer* pServer;
    BLECharacteristic* movementChar;
    BLECharacteristic* sensorChar;
    int connectedDevices;
    
public:
    BluetoothManager();
    
    void begin();
    void handleCommands();
    void sendSensorData(int distance);
    void sendMovementData(String data);  // لإرسال بيانات SLAM
    int getConnectedDevices();
    BLEServer* getServer();  // للوصول للـ Server من خارج الكلاس
    
    // للوصول من Callbacks
    void incrementConnections();
    void decrementConnections();
    void processCommand(String cmd);
};

extern BluetoothManager bluetooth;

#endif

