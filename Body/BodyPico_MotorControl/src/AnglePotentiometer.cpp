#include "AnglePotentiometer.h"
#include <algorithm>

AnglePotentiometer::AnglePotentiometer(uint8_t pin, uint16_t calibration0, uint16_t calibration1): 
    _pin(pin),
    _calibration0(calibration0),
    _calibration1(calibration1) {}

void AnglePotentiometer::setup() {
    pinMode(_pin, INPUT);
    
    const float span = static_cast<float>(_calibration1)
                     - _calibration0;

    _angleFactor = (span != 0.0f) ? (CALLIBRATION_POINT1 - CALLIBRATION_POINT0) / span : 0.0f;
    _valid = false;
}

void AnglePotentiometer::update() {
    uint16_t samples[5];

    for (auto& sample : samples) {
        sample = analogRead(_pin);
    }

    std::sort(samples, samples + 5);
    _rawValue = samples[2];
    const float raw = _rawValue;

    if (_angleFactor == 0.0f) return;

        _currentAngle = CALLIBRATION_POINT0
                  + (static_cast<float>(_rawValue) - _calibration0)
                  * _angleFactor;
    _lastUpdate = millis();
    _valid = true;
}

float AnglePotentiometer::getAngle() const {
    return _currentAngle;
}

bool AnglePotentiometer::isValid() const {
    return _valid && (static_cast<uint32_t>(millis()) - _lastUpdate < 500U);
}

uint16_t AnglePotentiometer::getRawValue() const {
    return _rawValue;
}