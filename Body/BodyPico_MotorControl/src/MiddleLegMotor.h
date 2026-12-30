#ifndef MIDDLE_FOOT_MOTOR_H
#define MIDDLE_FOOT_MOTOR_H

#include "MotorBase.h"

class MiddleLegMotor : public MotorBase {
public:
    MiddleLegMotor(uint8_t enablePin, uint8_t pulsePin, uint8_t directionPin,
                    int32_t stepsPerRev);

    void setup() override;
    void update() override;
    void jog(uint8_t velocity, bool direction);  // expires after JOG_TIMEOUT_US

private:
    static constexpr uint64_t JOG_TIMEOUT_US = 200000ULL;  // 2 missed repeats
    uint64_t _lastJogUs = 0;
    bool _jogDirection = false;
};

#endif // MIDDLE_FOOT_MOTOR_H
