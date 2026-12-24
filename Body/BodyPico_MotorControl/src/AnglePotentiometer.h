
#ifndef ANGLE_POTENTIOMETER_H
#define ANGLE_POTENTIOMETER_H
 
#include <Arduino.h>

#define CALLIBRATION_POINT0 0.0f
#define CALLIBRATION_POINT1 -20.0f

class AnglePotentiometer {
public:
    AnglePotentiometer(uint8_t pin, uint16_t calibration0, uint16_t calibration1);

    void setup();
    void update();
    float getAngle() const;
    bool isValid() const;
    uint16_t getRawValue() const;

private:
    uint8_t _pin;
    uint16_t _calibration0;
    uint16_t _calibration1;
    
    uint16_t _rawValue = 0;
    float _currentAngle = 0.0f;
    bool _valid = false;
    uint32_t _lastUpdate = 0;
    float _angleFactor = 0.0f;
};

#endif