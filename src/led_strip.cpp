#include "led_strip.h"
#include "config.h"

// ================================================================================================
// 💡 LED STRIP IMPLEMENTATION
// ================================================================================================

LEDStripController::LEDStripController() {
    strip = nullptr;
    isOn = false;
    currentBrightness = LED_STRIP_BRIGHTNESS;
    currentMode = 0;  // off
    currentColor = 0;
    
    lastRainbowUpdate = 0;
    rainbowHue = 0;
    
    lastWipeUpdate = 0;
    wipePosition = 0;
    wipeColor = 0;
    
    lastFadeUpdate = 0;
    fadeValue = 0;
    fadeDirection = true;
    
    lastRandomUpdate = 0;
}

void LEDStripController::begin() {
    strip = new Adafruit_NeoPixel(LED_STRIP_COUNT, LED_STRIP_PIN, NEO_GRB + NEO_KHZ800);
    strip->begin();
    strip->setBrightness(currentBrightness);
    strip->show();  // Initialize all pixels to 'off'
    
    #if DEBUG_MODE
    Serial.println("✅ LED Strip initialized");
    Serial.printf("   Pin: %d\n", LED_STRIP_PIN);
    Serial.printf("   Count: %d LEDs\n", LED_STRIP_COUNT);
    Serial.printf("   Brightness: %d\n", currentBrightness);
    #endif
}

void LEDStripController::update() {
    if (!isOn || currentMode == 0) {
        return;
    }
    
    switch (currentMode) {
        case 2:  // Rainbow
            updateRainbow();
            break;
        case 3:  // Wipe
            updateWipe();
            break;
        case 4:  // Fade
            updateFade();
            break;
        case 5:  // Random
            updateRandom();
            break;
        default:
            break;
    }
}

void LEDStripController::turnOn() {
    isOn = true;
    if (currentMode == 0) {
        setModeSolid(255, 255, 255);  // Default white
    }
    
    #if DEBUG_MODE
    Serial.println("💡 LED Strip ON");
    #endif
}

void LEDStripController::turnOff() {
    isOn = false;
    currentMode = 0;
    setAllPixels(0);
    
    #if DEBUG_MODE
    Serial.println("💡 LED Strip OFF");
    #endif
}

void LEDStripController::toggle() {
    if (isOn) {
        turnOff();
    } else {
        turnOn();
    }
}

bool LEDStripController::isEnabled() {
    return isOn;
}

void LEDStripController::setBrightness(uint8_t brightness) {
    currentBrightness = brightness;
    strip->setBrightness(brightness);
    strip->show();
    
    #if DEBUG_MODE
    Serial.printf("💡 Brightness: %d\n", brightness);
    #endif
}

uint8_t LEDStripController::getBrightness() {
    return currentBrightness;
}

void LEDStripController::setColor(uint8_t r, uint8_t g, uint8_t b) {
    setColor(strip->Color(r, g, b));
}

void LEDStripController::setColor(uint32_t color) {
    currentColor = color;
    setModeSolid((color >> 16) & 0xFF, (color >> 8) & 0xFF, color & 0xFF);
}

void LEDStripController::setAllPixels(uint32_t color) {
    for(int i = 0; i < strip->numPixels(); i++) {
        strip->setPixelColor(i, color);
    }
    strip->show();
}

void LEDStripController::setModeOff() {
    turnOff();
}

void LEDStripController::setModeSolid(uint8_t r, uint8_t g, uint8_t b) {
    currentMode = 1;
    currentColor = strip->Color(r, g, b);
    setAllPixels(currentColor);
    isOn = true;
    
    #if DEBUG_MODE
    Serial.printf("💡 Mode: Solid Color (R:%d G:%d B:%d)\n", r, g, b);
    #endif
}

void LEDStripController::setModeRainbow() {
    currentMode = 2;
    rainbowHue = 0;
    isOn = true;
    
    #if DEBUG_MODE
    Serial.println("💡 Mode: Rainbow");
    #endif
}

void LEDStripController::setModeWipe(uint8_t r, uint8_t g, uint8_t b) {
    currentMode = 3;
    wipeColor = strip->Color(r, g, b);
    wipePosition = 0;
    setAllPixels(0);  // Clear first
    isOn = true;
    
    #if DEBUG_MODE
    Serial.printf("💡 Mode: Color Wipe (R:%d G:%d B:%d)\n", r, g, b);
    #endif
}

void LEDStripController::setModeFade() {
    currentMode = 4;
    fadeValue = 0;
    fadeDirection = true;
    isOn = true;
    
    #if DEBUG_MODE
    Serial.println("💡 Mode: Fade");
    #endif
}

void LEDStripController::setModeRandom() {
    currentMode = 5;
    isOn = true;
    
    #if DEBUG_MODE
    Serial.println("💡 Mode: Random Colors");
    #endif
}

uint8_t LEDStripController::getMode() {
    return currentMode;
}

String LEDStripController::getModeName() {
    switch (currentMode) {
        case 0: return "OFF";
        case 1: return "SOLID";
        case 2: return "RAINBOW";
        case 3: return "WIPE";
        case 4: return "FADE";
        case 5: return "RANDOM";
        default: return "UNKNOWN";
    }
}

// Quick color presets
void LEDStripController::setRed() {
    setModeSolid(255, 0, 0);
}

void LEDStripController::setGreen() {
    setModeSolid(0, 255, 0);
}

void LEDStripController::setBlue() {
    setModeSolid(0, 0, 255);
}

void LEDStripController::setWhite() {
    setModeSolid(255, 255, 255);
}

void LEDStripController::setYellow() {
    setModeSolid(255, 255, 0);
}

void LEDStripController::setCyan() {
    setModeSolid(0, 255, 255);
}

void LEDStripController::setMagenta() {
    setModeSolid(255, 0, 255);
}

void LEDStripController::setOrange() {
    setModeSolid(255, 165, 0);
}

void LEDStripController::setPurple() {
    setModeSolid(128, 0, 128);
}

// ================================================================================================
// 🎨 Animation Updates
// ================================================================================================

void LEDStripController::updateRainbow() {
    unsigned long currentTime = millis();
    
    if (currentTime - lastRainbowUpdate >= 10) {  // Update every 10ms
        lastRainbowUpdate = currentTime;
        
        for(int i = 0; i < strip->numPixels(); i++) {
            int pixelHue = rainbowHue + (i * 65536L / strip->numPixels());
            strip->setPixelColor(i, strip->gamma32(strip->ColorHSV(pixelHue)));
        }
        strip->show();
        
        rainbowHue += 256;
        if (rainbowHue >= 65536) {
            rainbowHue = 0;
        }
    }
}

void LEDStripController::updateWipe() {
    unsigned long currentTime = millis();
    
    if (currentTime - lastWipeUpdate >= 50) {  // Update every 50ms
        lastWipeUpdate = currentTime;
        
        strip->setPixelColor(wipePosition, wipeColor);
        strip->show();
        
        wipePosition++;
        if (wipePosition >= strip->numPixels()) {
            wipePosition = 0;
            setAllPixels(0);  // Clear and restart
        }
    }
}

void LEDStripController::updateFade() {
    unsigned long currentTime = millis();
    
    if (currentTime - lastFadeUpdate >= 5) {  // Update every 5ms
        lastFadeUpdate = currentTime;
        
        setAllPixels(strip->Color(fadeValue, fadeValue, fadeValue));
        
        if (fadeDirection) {
            fadeValue++;
            if (fadeValue >= 255) {
                fadeDirection = false;
            }
        } else {
            fadeValue--;
            if (fadeValue == 0) {
                fadeDirection = true;
            }
        }
    }
}

void LEDStripController::updateRandom() {
    unsigned long currentTime = millis();
    
    if (currentTime - lastRandomUpdate >= 500) {  // Update every 500ms
        lastRandomUpdate = currentTime;
        
        uint8_t r = random(256);
        uint8_t g = random(256);
        uint8_t b = random(256);
        
        setAllPixels(strip->Color(r, g, b));
    }
}

// Global instance
LEDStripController ledStrip;

