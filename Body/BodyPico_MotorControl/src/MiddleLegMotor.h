#ifndef MIDDLE_FOOT_MOTOR_H
#define MIDDLE_FOOT_MOTOR_H

#include "MotorBase.h"

class MiddleLegMotor : public MotorBase {
public:
    MiddleLegMotor(uint8_t enablePin, uint8_t pulsePin, uint8_t directionPin,
                    int32_t stepsPerRev);

    void setup() override;
    void update() override;
};

#endif // MIDDLE_FOOT_MOTOR_H
