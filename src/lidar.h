#ifndef LIDAR_H
#define LIDAR_H

#include <Arduino.h>
#include "rplidar.h"

// ==================================================================
// LIDAR MANAGER - Multi-Type Support (RPLiDAR A1 + LD19/NMOD2)
// ==================================================================

// Baud Rates
#define RPLIDAR_BAUD_RATE 115200
#define LD19_BAUD_RATE 230400

// Lidar Type Enumeration
enum LidarType {
    LIDAR_TYPE_UNKNOWN = 0,
    LIDAR_TYPE_RPLIDAR = 1,     // RPlidar A1 (A5 5A protocol)
    LIDAR_TYPE_LD19 = 2         // LD19/NMOD2 (55 AA 07 0C protocol)
};

class LidarManager {
private:
    HardwareSerial* lidarSerial;
    RPlidar* rplidar;
    
    // Lidar Type Detection
    LidarType detectedType;
    bool typeDetected;
    
    // LD19 Buffer & State
    static const int LD19_BUFFER_SIZE = 512;
    uint8_t ld19Buffer[LD19_BUFFER_SIZE];
    int ld19BufferIndex;
    static const int LD19_PACKET_SIZE = 44;
    static const int LD19_POINTS_PER_PACKET = 12;
    float ld19LastAngle;  // For rotation detection

    // Motor control
    int motorPin;
    int motorSpeed;
    bool isScanning;

    // Data storage
    struct ScanPoint {
        float angle;
        float distance;
        uint8_t quality;
        bool valid;
    };

    static const int MAX_POINTS = 360;
    ScanPoint scanData[MAX_POINTS];

    // Robot Pose
    struct RobotPose {
        float x = 0;
        float y = 0;
        float angle = 0;
    };
    RobotPose currentPose;

    // Statistics
    unsigned long lastUpdateTime;
    int pointCount;
    float minDistance;
    float maxDistance;

    // Debug printing control
    bool debugPrintEnabled;
    bool streamingEnabled;

    // FreeRTOS Task
    TaskHandle_t lidarTaskHandle;
    static void lidarTask(void* param);
    
    // Obstacle detection zones
    float frontMinDist;
    float backMinDist;
    float leftMinDist;
    float rightMinDist;

    // Static callback handler
    static LidarManager* instance;
    static void dataCallback(RPlidar* lidar, uint16_t dist, uint16_t angle_q6, uint8_t newRotFlag, int8_t quality);

    // Internal methods
    void processDataPoint(uint16_t dist, uint16_t angle_q6, uint8_t newRotFlag, int8_t quality);
    void updateZoneDistances();
    
    // LD19 Methods
    bool parseLD19Packet();
    void processLD19Data();
    LidarType detectLidarType();
    
public:
    LidarManager();
    ~LidarManager();

    void begin(int rx, int tx, int motorPwmPin);
    void startMotor();
    void stopMotor();
    void setMotorSpeed(int speed);

    bool startScan();
    void stopScan();
    void update();

    // Lidar Type
    LidarType getLidarType();
    String getLidarTypeName();

    // Data access
    bool isActive();
    int getPointCount();
    float getMinDistance();
    float getMaxDistance();

    // Zone distances
    float getFrontDistance();
    float getBackDistance();
    float getLeftDistance();
    float getRightDistance();

    float getDistanceAtAngle(int angle);

    // Debug control
    void enableDebugPrint(bool enable);
    bool isDebugPrintEnabled();

    // SLAM Data Streaming
    void startStreaming();
    void stopStreaming();
    bool isStreaming();
    String getAllScanPoints();

    // Robot Pose Management
    void updatePose(float deltaX, float deltaY, float deltaAngle);
    void setPose(float x, float y, float angle);
    void getPose(float &x, float &y, float &angle);
    void resetPose();

    // Status
    String getStatus();
};

extern LidarManager lidar;

#endif
