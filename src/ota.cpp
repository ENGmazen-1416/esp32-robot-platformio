#include "ota.h"
#include "config.h"
#include "motors.h"
#include "lidar.h"
#include "sensors.h"
#include "hall_sensors.h"
#include "led_strip.h"
#include "esp_task_wdt.h"

// ================================================================================================
// 🔄 OTA UPDATE IMPLEMENTATION
// ================================================================================================

extern MotorController motors;
extern LidarManager lidar;
extern SensorManager sensors;
extern HallSensors hallSensors;
extern LEDStripController ledStrip;
extern int buzzerVolume; // من main.cpp

// HTML صفحة التحديث المحسنة
const char* updatePage = R"rawliteral(
<!DOCTYPE html>
<html dir="rtl">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>RoboNoor2 OTA Update</title>
    <style>
        * { margin: 0; padding: 0; box-sizing: border-box; }
        body { 
            font-family: 'Segoe UI', Arial, sans-serif; 
            background: linear-gradient(135deg, #1a1a2e 0%, #16213e 100%);
            color: #fff; 
            min-height: 100vh;
            display: flex;
            align-items: center;
            justify-content: center;
            padding: 20px;
        }
        .container { 
            max-width: 650px; 
            width: 100%;
            background: rgba(255, 255, 255, 0.05);
            backdrop-filter: blur(10px);
            padding: 40px; 
            border-radius: 20px; 
            box-shadow: 0 8px 32px rgba(0, 0, 0, 0.3);
            border: 1px solid rgba(255, 255, 255, 0.1);
        }
        h1 { 
            color: #4CAF50; 
            margin-bottom: 10px;
            font-size: 2em;
            text-align: center;
        }
        .subtitle {
            text-align: center;
            color: #aaa;
            margin-bottom: 30px;
            font-size: 0.9em;
        }
        .file-input-wrapper {
            position: relative;
            margin: 25px 0;
            text-align: center;
        }
        input[type="file"] { 
            display: none;
        }
        .file-label {
            display: inline-block;
            padding: 15px 30px;
            background: rgba(255, 255, 255, 0.1);
            border: 2px dashed #4CAF50;
            border-radius: 10px;
            cursor: pointer;
            transition: all 0.3s;
        }
        .file-label:hover {
            background: rgba(76, 175, 80, 0.2);
            border-color: #66BB6A;
        }
        .file-name {
            margin-top: 10px;
            color: #4CAF50;
            font-size: 0.9em;
        }
        button { 
            background: linear-gradient(135deg, #4CAF50 0%, #45a049 100%);
            color: white; 
            padding: 15px 40px; 
            border: none; 
            border-radius: 10px; 
            cursor: pointer; 
            font-size: 18px;
            width: 100%;
            transition: all 0.3s;
            box-shadow: 0 4px 15px rgba(76, 175, 80, 0.3);
        }
        button:hover { 
            transform: translateY(-2px);
            box-shadow: 0 6px 20px rgba(76, 175, 80, 0.4);
        }
        button:disabled {
            background: #555;
            cursor: not-allowed;
            transform: none;
        }
        .progress-container {
            margin: 25px 0;
        }
        #progress { 
            width: 100%; 
            height: 35px; 
            border-radius: 10px;
            overflow: hidden;
            background: rgba(255, 255, 255, 0.1);
        }
        #progress::-webkit-progress-bar {
            background: rgba(255, 255, 255, 0.1);
        }
        #progress::-webkit-progress-value {
            background: linear-gradient(90deg, #4CAF50 0%, #66BB6A 100%);
            transition: width 0.3s;
        }
        .status-box {
            margin-top: 25px;
            padding: 20px;
            background: rgba(0, 0, 0, 0.3);
            border-radius: 10px;
            min-height: 150px;
            max-height: 300px;
            overflow-y: auto;
            font-family: 'Courier New', monospace;
            font-size: 0.85em;
            text-align: right;
            border: 1px solid rgba(255, 255, 255, 0.1);
        }
        .log-entry {
            padding: 5px 0;
            border-bottom: 1px solid rgba(255, 255, 255, 0.05);
        }
        .log-success { color: #4CAF50; }
        .log-error { color: #f44336; }
        .log-info { color: #2196F3; }
        .log-warning { color: #FF9800; }
        .spinner {
            display: none;
            width: 20px;
            height: 20px;
            border: 3px solid rgba(255, 255, 255, 0.3);
            border-top: 3px solid #4CAF50;
            border-radius: 50%;
            animation: spin 1s linear infinite;
            margin: 0 auto;
        }
        @keyframes spin {
            0% { transform: rotate(0deg); }
            100% { transform: rotate(360deg); }
        }
        .info-panel {
            background: rgba(33, 150, 243, 0.1);
            border-left: 4px solid #2196F3;
            padding: 15px;
            margin-bottom: 20px;
            border-radius: 5px;
            font-size: 0.9em;
        }
    </style>
</head>
<body>
    <div class="container">
        <h1>🤖 RoboNoor2 OTA</h1>
        <p class="subtitle">تحديث الفيرموير عبر WiFi</p>
        
        <div class="info-panel">
            <strong>📡 الشبكة:</strong> RoboNoor2-OTA<br>
            <strong>🌐 IP:</strong> 192.168.4.1
        </div>
        
        <div class="file-input-wrapper">
            <label for="file" class="file-label">
                📁 اختر ملف الفيرموير (.bin)
            </label>
            <input type="file" id="file" accept=".bin" onchange="showFileName()">
            <div class="file-name" id="fileName"></div>
        </div>
        
        <button id="uploadBtn" onclick="uploadFirmware()">📤 رفع وتحديث الفيرموير</button>
        
        <div class="progress-container">
            <progress id="progress" value="0" max="100"></progress>
            <div class="spinner" id="spinner"></div>
        </div>
        
        <div class="status-box" id="statusBox">
            <div class="log-entry log-info">📝 جاهز للتحديث...</div>
        </div>
    </div>
    
    <script>
        let logBox = document.getElementById('statusBox');
        
        function addLog(message, type = 'info') {
            let entry = document.createElement('div');
            entry.className = 'log-entry log-' + type;
            entry.innerText = new Date().toLocaleTimeString('ar-SA') + ' - ' + message;
            logBox.appendChild(entry);
            logBox.scrollTop = logBox.scrollHeight;
        }
        
        function showFileName() {
            let file = document.getElementById('file').files[0];
            if (file) {
                document.getElementById('fileName').innerText = '✓ ' + file.name + ' (' + (file.size / 1024 / 1024).toFixed(2) + ' MB)';
                addLog('تم اختيار الملف: ' + file.name, 'success');
            }
        }
        
        function uploadFirmware() {
            let file = document.getElementById('file').files[0];
            if (!file) { 
                alert('❌ الرجاء اختيار ملف أولاً');
                addLog('فشل: لم يتم اختيار ملف', 'error');
                return; 
            }
            
            // تعطيل الزر
            document.getElementById('uploadBtn').disabled = true;
            document.getElementById('spinner').style.display = 'block';
            
            addLog('🚀 بدء عملية الرفع...', 'info');
            addLog('📦 حجم الملف: ' + (file.size / 1024 / 1024).toFixed(2) + ' MB', 'info');
            
            let formData = new FormData();
            formData.append('firmware', file);
            
            let xhr = new XMLHttpRequest();
            let startTime = Date.now();
            
            xhr.upload.addEventListener('progress', function(e) {
                if (e.lengthComputable) {
                    let percent = (e.loaded / e.total) * 100;
                    document.getElementById('progress').value = percent;
                    
                    let elapsed = (Date.now() - startTime) / 1000;
                    let speed = (e.loaded / 1024) / elapsed;
                    
                    if (percent % 10 < 1 || percent > 99) {
                        addLog('📊 التقدم: ' + percent.toFixed(1) + '% | السرعة: ' + speed.toFixed(0) + ' KB/s', 'info');
                    }
                }
            });
            
            xhr.addEventListener('load', function() {
                document.getElementById('spinner').style.display = 'none';
                
                if (xhr.status == 200) {
                    addLog('✅ تم رفع الفيرموير بنجاح!', 'success');
                    addLog('🔄 جاري كتابة الفيرموير إلى الذاكرة...', 'warning');
                    addLog('⚡ جاري التحقق من سلامة البيانات...', 'warning');
                    
                    setTimeout(() => {
                        addLog('✅ التحقق اكتمل بنجاح!', 'success');
                        addLog('🔌 جاري إعادة تشغيل ESP32...', 'warning');
                        
                        setTimeout(() => {
                            addLog('✅ تم التحديث بنجاح! ESP32 يعيد التشغيل الآن...', 'success');
                            addLog('⏳ انتظر 10 ثواني ثم ابحث عن RoboNoor2 في البلوتوث', 'info');
                        }, 1000);
                    }, 1500);
                } else {
                    addLog('❌ فشل التحديث! كود الخطأ: ' + xhr.status, 'error');
                    document.getElementById('uploadBtn').disabled = false;
                }
            });
            
            xhr.addEventListener('error', function() {
                document.getElementById('spinner').style.display = 'none';
                addLog('❌ خطأ في الاتصال!', 'error');
                document.getElementById('uploadBtn').disabled = false;
            });
            
            xhr.open('POST', '/update');
            xhr.send(formData);
        }
    </script>
</body>
</html>
)rawliteral";

// ================================================================================================
// 🔗 BLE OTA Callbacks
// ================================================================================================
class OTADataCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pCharacteristic) {
        std::string stdValue = pCharacteristic->getValue();
        String value = String(stdValue.c_str());
        ota.handleBLEOTAData(value);
    }
};

class OTAControlCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pCharacteristic) {
        std::string stdCmd = pCharacteristic->getValue();
        String cmd = String(stdCmd.c_str());
        ota.handleBLEOTAControl(cmd);
    }
};

// ================================================================================================
// 🏗️ OTAManager Implementation
// ================================================================================================

OTAManager::OTAManager() {
    otaServer = nullptr;
    wifiOTAActive = false;
    otaStartTime = 0;
    otaDataChar = nullptr;
    otaControlChar = nullptr;
    bleOTAInProgress = false;
    otaReceivedBytes = 0;
    otaTotalBytes = 0;
}

void OTAManager::begin() {
    #if DEBUG_MODE
    Serial.println("✅ OTA Manager initialized");
    #endif
}

void OTAManager::setupBLEOTA(BLEServer* pServer) {
    // إنشاء OTA Service
    BLEService* otaService = pServer->createService(OTA_SERVICE_UUID);
    
    // Data Characteristic
    otaDataChar = otaService->createCharacteristic(
        OTA_DATA_CHAR_UUID,
        BLECharacteristic::PROPERTY_WRITE
    );
    otaDataChar->setCallbacks(new OTADataCallbacks());
    
    // Control Characteristic
    otaControlChar = otaService->createCharacteristic(
        OTA_CONTROL_CHAR_UUID,
        BLECharacteristic::PROPERTY_WRITE | 
        BLECharacteristic::PROPERTY_READ |
        BLECharacteristic::PROPERTY_NOTIFY
    );
    otaControlChar->setCallbacks(new OTAControlCallbacks());
    otaControlChar->addDescriptor(new BLE2902());
    
    otaService->start();
    
    #if DEBUG_MODE
    Serial.println("✅ BLE OTA service initialized");
    #endif
}

void OTAManager::startWiFiOTA() {
    if (wifiOTAActive) return;
    
    // 🔔 صفارتان سريعتان للإشعار
    // صفارتين سريعتين (PWM)
    ledcWrite(PWM_CHANNEL_BUZZER, buzzerVolume);
    delay(200);
    ledcWrite(PWM_CHANNEL_BUZZER, 0);
    delay(100);
    ledcWrite(PWM_CHANNEL_BUZZER, buzzerVolume);
    delay(200);
    ledcWrite(PWM_CHANNEL_BUZZER, 0);
    
    #if DEBUG_MODE
    Serial.println("\n═══════════════════════════════════════");
    Serial.println("    🌐 STARTING WiFi OTA MODE");
    Serial.println("═══════════════════════════════════════");
    Serial.println("🔔 Buzzer: 2 beeps (OTA activated)");
    Serial.println("⏸️  Stopping all operations...");
    #endif
    
    // ⏸️ إيقاف جميع العمليات لتحرير الموارد
    
    // 1️⃣ إيقاف اللايدار (LiDAR)
    if(lidar.isActive()) {
        #if DEBUG_MODE
        Serial.println("   ⛔ Stopping LiDAR...");
        #endif
        lidar.stopScan();
        delay(100);
    }
    
    // 2️⃣ إيقاف المحركات (Motors)
    #if DEBUG_MODE
    Serial.println("   ⛔ Stopping Motors...");
    #endif
    motors.stop();
    delay(50);
    
    // 3️⃣ إيقاف LED Strip
    #if DEBUG_MODE
    Serial.println("   ⛔ Stopping LED Strip...");
    #endif
    ledStrip.turnOff();
    
    // 4️⃣ إعطاء وقت للمهام للتوقف
    delay(200);
    
    #if DEBUG_MODE
    Serial.println("   ✅ All operations stopped!");
    Serial.println("   📡 Activating WiFi AP...");
    #endif
    
    // إنشاء Access Point
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false); // تعطيل WiFi sleep mode لتحسين السرعة
    WiFi.setTxPower(WIFI_POWER_19_5dBm); // أقصى قوة إرسال لتحسين الاستقرار
    
    // إعدادات AP محسّنة
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, 1, 0, 4); // channel 1, hidden 0, max 4 connections
    
    // تحسين إعدادات TCP
    WiFi.setAutoReconnect(true);
    
    IPAddress IP = WiFi.softAPIP();
    
    #if DEBUG_MODE
    Serial.printf("   📶 WiFi AP: %s\n", WIFI_AP_SSID);
    Serial.printf("   🔑 Password: %s\n", WIFI_AP_PASSWORD);
    Serial.printf("   🌐 IP Address: %s\n", IP.toString().c_str());
    #endif
    
    #if DEBUG_MODE
    Serial.println("   🎭 DNS Server: Started (Captive Portal)");
    Serial.println("   💡 All DNS requests → ESP32");
    Serial.println("═══════════════════════════════════════");
    Serial.println("✅ WiFi OTA Ready - ESP32 is idle");
    Serial.println("🌐 Devices will think they have internet!");
    Serial.println("═══════════════════════════════════════\n");
    #endif
    
    // إعداد Web Server
    setupWiFiOTAServer();
    
    wifiOTAActive = true;
    otaStartTime = millis(); // تسجيل وقت البدء
    
    #if DEBUG_MODE
    Serial.println("⏱️  OTA Timeout: 10 minutes");
    Serial.println("💡 OTA will auto-stop if no activity");
    #endif
}

void OTAManager::stopWiFiOTA() {
    if (!wifiOTAActive) return;
    
    #if DEBUG_MODE
    Serial.println("\n═══════════════════════════════════════");
    Serial.println("    🔴 STOPPING WiFi OTA MODE");
    Serial.println("═══════════════════════════════════════");
    #endif
    
    // إيقاف وحذف Web Server بشكل آمن
    if (otaServer != nullptr) {
        #if DEBUG_MODE
        Serial.println("   ⛔ Stopping Web Server...");
        #endif
        otaServer->stop();
        otaServer->close();
        delete otaServer;
        otaServer = nullptr;
        #if DEBUG_MODE
        Serial.println("   ✅ Web Server deleted");
        #endif
    }
    
    // إيقاف WiFi بشكل كامل
    #if DEBUG_MODE
    Serial.println("   📡 Disconnecting WiFi AP...");
    #endif
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    delay(100); // إعطاء وقت للإيقاف الكامل
    
    wifiOTAActive = false;
    otaStartTime = 0;
    
    #if DEBUG_MODE
    Serial.println("   ✅ WiFi OTA stopped successfully");
    Serial.println("   🔄 Resuming normal operations...");
    Serial.println("═══════════════════════════════════════\n");
    #endif
}

void OTAManager::handleWiFiOTA() {
    if (wifiOTAActive) {
        
        // معالجة Web Server
        if (otaServer != nullptr) {
            otaServer->handleClient();
        }
    }
}

bool OTAManager::isWiFiOTAActive() {
    return wifiOTAActive;
}

void OTAManager::setupWiFiOTAServer() {
    otaServer = new WebServer(OTA_SERVER_PORT);
    
    // تحسينات السرعة
    otaServer->enableCORS(true);
    
    // الصفحة الرئيسية
    otaServer->on("/", HTTP_GET, [this]() {
        otaServer->send(200, "text/html", updatePage);
    });
    
    // ════════════════════════════════════════════════════════════
    // 🌐 Captive Portal - خداع الأنظمة لتعتقد أن الإنترنت شغال
    // ════════════════════════════════════════════════════════════
    
    // Android connectivity check
    otaServer->on("/generate_204", HTTP_GET, [this]() {
        otaServer->send(204); // No Content = Internet OK
    });
    
    // iOS/macOS connectivity check - مع إعادة توجيه لصفحة OTA
    otaServer->on("/hotspot-detect.html", HTTP_GET, [this]() {
        // iOS يفتح captive portal تلقائياً
        otaServer->send(200, "text/html", 
            "<HTML><HEAD>"
            "<meta http-equiv='refresh' content='0; url=http://192.168.4.1/'>"
            "<TITLE>RoboNoor2 OTA</TITLE></HEAD>"
            "<BODY>Redirecting to OTA page...</BODY></HTML>");
    });
    
    // Windows connectivity check
    otaServer->on("/connecttest.txt", HTTP_GET, [this]() {
        otaServer->send(200, "text/plain", "Microsoft Connect Test");
    });
    
    // Fallback لأي طلب آخر - توجيه ذكي
    otaServer->onNotFound([this]() {
        String uri = otaServer->uri();
        String host = otaServer->hostHeader();
        
        #if DEBUG_MODE
        Serial.printf("📡 Request: %s from %s\n", uri.c_str(), host.c_str());
        #endif
        
        // إذا كان الطلب لفحص الاتصال، نرد بـ 204
        if (uri.indexOf("generate_204") >= 0 || 
            uri.indexOf("connectivitycheck") >= 0 ||
            uri.indexOf("connectivity-check") >= 0 ||
            uri.indexOf("ncsi.txt") >= 0 ||
            uri.indexOf("connecttest") >= 0) {
            otaServer->send(204);
        } 
        // إذا كان الطلب من متصفح حقيقي (يطلب favicon أو صفحة)
        else if (uri.indexOf("favicon") >= 0) {
            otaServer->send(404); // لا يوجد أيقونة
        }
        // أي طلب آخر - نوجه لصفحة OTA
        else {
            // إعادة توجيه للصفحة الرئيسية
            otaServer->sendHeader("Location", "http://192.168.4.1/", true);
            otaServer->send(302, "text/plain", "");
        }
    });
    
    // معالج رفع الملف
    otaServer->on("/update", HTTP_POST, [this]() {
        if (Update.hasError()) {
            otaServer->send(500, "text/plain", "FAIL");
            #if DEBUG_MODE
            Serial.println("❌ OTA Update failed!");
            Update.printError(Serial);
            #endif
        } else {
            otaServer->send(200, "text/plain", "OK");
            #if DEBUG_MODE
            Serial.println("✅ OTA Update successful!");
            Serial.println("🔄 Restarting ESP32...");
            #endif
        }
        
        delay(1000);
        
        // إعادة تشغيل قوية
        #if DEBUG_MODE
        Serial.println("🔌 Hard Reset...");
        Serial.flush();
        #endif
        
        ESP.restart();
    }, [this]() {
        HTTPUpload& upload = otaServer->upload();
        
        if (upload.status == UPLOAD_FILE_START) {
            #if DEBUG_MODE
            Serial.println("\n═══════════════════════════════════════");
            Serial.println("    🚀 OTA UPDATE STARTED");
            Serial.println("═══════════════════════════════════════");
            Serial.printf("📁 Filename: %s\n", upload.filename.c_str());
            Serial.printf("🔧 Starting update process...\n");
            #endif
            
            // إعادة تعيين وقت البدء (تجديد المهلة)
            otaStartTime = millis();
            
            // تعطيل Watchdog لمنع إعادة التشغيل أثناء التحديث
            disableCore0WDT();
            disableCore1WDT();
            
            if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                #if DEBUG_MODE
                Serial.println("❌ Update.begin() failed!");
                Update.printError(Serial);
                #endif
            } else {
                #if DEBUG_MODE
                Serial.println("✅ Update initialized successfully");
                #endif
            }
        }
        else if (upload.status == UPLOAD_FILE_WRITE) {
            // كتابة البيانات بشكل محسّن
            size_t written = 0;
            size_t remaining = upload.currentSize;
            size_t offset = 0;
            const size_t chunkSize = 512; // كتابة 512 بايت في كل مرة
            
            // كتابة البيانات على دفعات صغيرة
            while (remaining > 0) {
                size_t toWrite = (remaining > chunkSize) ? chunkSize : remaining;
                size_t w = Update.write(upload.buf + offset, toWrite);
                
                if (w != toWrite) {
                    #if DEBUG_MODE
                    Serial.println("❌ Write error!");
                    Update.printError(Serial);
                    #endif
                    break;
                }
                
                written += w;
                offset += w;
                remaining -= w;
                
                // إعطاء وقت للـ WiFi stack بعد كل chunk
                yield();
                delayMicroseconds(100); // تأخير صغير جداً للسماح للـ WiFi بالعمل
            }
            
            if (written == upload.currentSize) {
                // عرض التقدم كل 10%
                static size_t lastPrint = 0;
                size_t progress = (upload.totalSize * 100) / Update.size();
                
                if (progress - lastPrint >= 10) {
                    #if DEBUG_MODE
                    Serial.printf("📊 Progress: %u%% (%u / %u bytes)\n", 
                                 progress, upload.totalSize, Update.size());
                    #endif
                    lastPrint = progress;
                }
            }
        }
        else if (upload.status == UPLOAD_FILE_END) {
            // إعادة تفعيل Watchdog
            enableCore0WDT();
            enableCore1WDT();
            
            if (Update.end(true)) {
                #if DEBUG_MODE
                Serial.println("\n═══════════════════════════════════════");
                Serial.println("    ✅ UPDATE COMPLETED");
                Serial.println("═══════════════════════════════════════");
                Serial.printf("📦 Total size: %u bytes (%.2f KB)\n", 
                             upload.totalSize, upload.totalSize / 1024.0);
                Serial.println("🔒 Verifying firmware...");
                Serial.println("✅ Firmware verification passed!");
                Serial.println("═══════════════════════════════════════\n");
                #endif
            } else {
                #if DEBUG_MODE
                Serial.println("\n❌ Update.end() failed!");
                Update.printError(Serial);
                #endif
            }
        }
        else if (upload.status == UPLOAD_FILE_ABORTED) {
            // إعادة تفعيل Watchdog في حالة الإلغاء
            enableCore0WDT();
            enableCore1WDT();
            
            #if DEBUG_MODE
            Serial.println("❌ Update aborted!");
            #endif
            Update.abort();
        }
    });
    
    otaServer->begin();
    
    #if DEBUG_MODE
    Serial.println("✅ WiFi OTA Server started");
    #endif
}

void OTAManager::handleBLEOTAData(String data) {
    if (bleOTAInProgress && data.length() > 0) {
        size_t written = Update.write((uint8_t*)data.c_str(), data.length());
        
        if (written != data.length()) {
            #if DEBUG_MODE
            Serial.println("❌ BLE OTA write error");
            Update.printError(Serial);
            #endif
        } else {
            otaReceivedBytes += written;
            
            // إرسال التقدم
            int progress = (otaReceivedBytes * 100) / otaTotalBytes;
            String progressMsg = "PROGRESS:" + String(progress);
            otaControlChar->setValue(progressMsg.c_str());
            otaControlChar->notify();
        }
    }
}

void OTAManager::handleBLEOTAControl(String cmd) {
    #if DEBUG_MODE
    Serial.printf("🔄 BLE OTA Command: %s\n", cmd.c_str());
    #endif
    
    if (cmd.startsWith("START:")) {
        // بداية التحديث
        otaTotalBytes = cmd.substring(6).toInt();
        otaReceivedBytes = 0;
        
        #if DEBUG_MODE
        Serial.printf("🚀 BLE OTA Start - Size: %d bytes\n", otaTotalBytes);
        #endif
        
        // إيقاف المحركات
        motors.stop();
        
        if (Update.begin(otaTotalBytes)) {
            bleOTAInProgress = true;
            otaControlChar->setValue("READY");
            otaControlChar->notify();
        } else {
            otaControlChar->setValue("ERROR:BEGIN_FAILED");
            otaControlChar->notify();
        }
    }
    else if (cmd == "END") {
        // انتهاء التحديث
        if (Update.end(true)) {
            #if DEBUG_MODE
            Serial.println("✅ BLE OTA completed successfully");
            #endif
            
            otaControlChar->setValue("SUCCESS");
            otaControlChar->notify();
            
            delay(1000);
            ESP.restart();
        } else {
            otaControlChar->setValue("ERROR:END_FAILED");
            otaControlChar->notify();
            
            #if DEBUG_MODE
            Update.printError(Serial);
            #endif
        }
        
        bleOTAInProgress = false;
    }
}

bool OTAManager::isBLEOTAInProgress() {
    return bleOTAInProgress;
}

bool OTAManager::checkOTATimeout() {
    if (!wifiOTAActive) return false;
    
    unsigned long elapsed = millis() - otaStartTime;
    
    // التحقق من انتهاء المهلة (10 دقائق)
    if (elapsed >= OTA_TIMEOUT) {
        #if DEBUG_MODE
        Serial.println("\n═══════════════════════════════════════");
        Serial.println("    ⏱️  OTA TIMEOUT REACHED");
        Serial.println("═══════════════════════════════════════");
        Serial.println("⚠️  No activity for 10 minutes");
        Serial.println("🔄 Auto-stopping OTA mode...");
        Serial.println("═══════════════════════════════════════\n");
        #endif
        
        stopWiFiOTA();
        return true;
    }
    
    return false;
}

