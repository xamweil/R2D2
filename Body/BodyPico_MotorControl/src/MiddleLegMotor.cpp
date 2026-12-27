#include "MiddleLegMotor.h"
#include "MotorBase.h"

MiddleLegMotor::MiddleLegMotor(uint8_t enablePin, uint8_t pulsePin, uint8_t directionPin,
                    int32_t stepsPerRev): MotorBase(enablePin, pulsePin, directionPin, stepsPerRev, 1.0F){}

void MiddleLegMotor::setup() {
    _setupBase();
}

void MiddleLegMotor::update() {
    uint64_t now = time_us_64();
    uint64_t dt_us = now - _lastUpdate;

    if (dt_us < 10000ULL) return;

    _stepUpdate(dt_us);

    uint32_t targetFreq = _velocityToFrequency(_targetVelocity);
    _rampFrequencyTo(targetFreq);

    _applyMotorState();
}
