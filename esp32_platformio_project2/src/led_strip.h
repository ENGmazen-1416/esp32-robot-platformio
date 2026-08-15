#ifndef LED_STRIP_H
#define LED_STRIP_H

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

// ================================================================================================
// 💡 LED STRIP CONTROLLER
// ================================================================================================

class LEDStripController {
private:
    Adafruit_NeoPixel* strip;
    bool isOn;
    uint8_t currentBrightness;
    uint8_t currentMode;  // 0=off, 1=solid, 2=rainbow, 3=wipe, 4=fade, 5=random
    uint32_t currentColor;
    
    // Rainbow animation state
    unsigned long lastRainbowUpdate;
    uint16_t rainbowHue;
    
    // Wipe animation state
    unsigned long lastWipeUpdate;
    int wipePosition;
    uint32_t wipeColor;
    
    // Fade animation state
    unsigned long lastFadeUpdate;
    uint8_t fadeValue;
    bool fadeDirection;  // true=up, false=down
    
    // Random animation state
    unsigned long lastRandomUpdate;
    
public:
    LEDStripController();
    
    void begin();
    void update();  // يُستدعى في loop() لتحديث الأنيميشن
    
    // Basic control
    void turnOn();
    void turnOff();
    void toggle();
    bool isEnabled();
    
    // Brightness control
    void setBrightness(uint8_t brightness);
    uint8_t getBrightness();
    
    // Color control
    void setColor(uint8_t r, uint8_t g, uint8_t b);
    void setColor(uint32_t color);
    void setAllPixels(uint32_t color);
    
    // Animation modes
    void setModeOff();
    void setModeSolid(uint8_t r, uint8_t g, uint8_t b);
    void setModeRainbow();
    void setModeWipe(uint8_t r, uint8_t g, uint8_t b);
    void setModeFade();
    void setModeRandom();
    
    // Get current mode
    uint8_t getMode();
    String getModeName();
    
    // Quick presets
    void setRed();
    void setGreen();
    void setBlue();
    void setWhite();
    void setYellow();
    void setCyan();
    void setMagenta();
    void setOrange();
    void setPurple();
    
private:
    void updateRainbow();
    void updateWipe();
    void updateFade();
    void updateRandom();
};

extern LEDStripController ledStrip;

#endif

