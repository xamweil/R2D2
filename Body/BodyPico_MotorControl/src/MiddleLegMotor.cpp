#include "MiddleLegMotor.h"
#include "MotorBase.h"

MiddleLegMotor::MiddleLegMotor(uint8_t enablePin, uint8_t pulsePin, uint8_t directionPin,
                    int32_t stepsPerRev): MotorBase(enablePin, pulsePin, directionPin, stepsPerRev, 1.0F){}

void MiddleLegMotor::setup() {
    _setupBase();
}


void MiddleLegMotor::jog(uint8_t velocity, bool direction) {
    _jogDirection = direction;
    _lastJogUs = time_us_64();
    setTargetVelocity(velocity);
}

void MiddleLegMotor::update() {
    uint64_t now = time_us_64();
    uint64_t dt_us = now - _lastUpdate;

    if (dt_us < 10000ULL) return;

    if (now - _lastJogUs > JOG_TIMEOUT_US) {
        _targetVelocity = 0;
    }

    _stepUpdate(dt_us);

    // ramp to zero before reversing
    if (_jogDirection != _direction && _frequency == 0) {
        _direction = _jogDirection;
    }
    const bool reversing = _jogDirection != _direction;
    _rampFrequencyTo(reversing ? 0 : _velocityToFrequency(_targetVelocity));

    _applyMotorState();
}
