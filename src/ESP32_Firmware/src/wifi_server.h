#ifndef WIFI_SERVER_H
#define WIFI_SERVER_H

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "config.h"
#include "lidar_reader.h"

class RoboWifiServer {
public:
    void begin();
    void sendScanData(ScanPoint* points, int count, float scanRate);
    bool hasClient();

private:
    AsyncWebServer httpServer = AsyncWebServer(HTTP_PORT);
    WiFiServer tcpServer = WiFiServer(TCP_PORT);
    WiFiClient tcpClient;
    
    // بيانات آخر مسح للصفحة التشخيصية
    String lastScanJson = "[]";
    float lastScanRate = 0;
    int lastPointCount = 0;
    bool clientConnected = false;

    void setupWiFiAP();
    void setupHTTPServer();
    void setupTCPServer();
    String buildScanJson(ScanPoint* points, int count);
    String getDiagnosticPage();
};

#endif
