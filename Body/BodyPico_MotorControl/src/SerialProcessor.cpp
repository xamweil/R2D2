#include "SerialProcessor.h"

#include <Arduino.h>
#include <cstring>

// ============================================================================
// MOTOR PIN MAP (RP2040 Pico)
//
// Motor Index Mapping
// 0 : M_mid
// 1 : M_head
// 2 : M_shoulder_l
// 3 : M_shoulder_r
//
// Pin Layout
//
//                ENABLE   STEP(PULSE)   DIR
// M_mid          GP2      GP6           GP21
// M_head         GP3      GP7           GP20
// M_shoulder_l   GP4      GP8           GP19
// M_shoulder_r   GP4      GP9           GP18
//
// Notes
// - ENABLE pins are shared per motor group
// - LOW = motor enabled (driver logic)
// - STEP pins must support PWM
// - DIR pins are standard GPIO
// ============================================================================

SerialProcessor::SerialProcessor()
    : imus_{},
    sensorVoting_{SensorVoting::Inputs{
          imus_[IMU_BODY],
          imus_[IMU_LEG_L_LEG],
          imus_[IMU_LEG_R_LEG],
          imus_[IMU_LEG_L_FOOT],
          imus_[IMU_LEG_R_FOOT],
          imus_[IMU_HEAD],
          shoulderPotLeft_,
          shoulderPotRight_
      }},
      motors_{
          HeadMotor(2, 6, 21, 200),                              // middleLeg (index 0)
          HeadMotor(3, 7, 20, 200 * 8),                          // head      (index 1)
          ShoulderMotor(4, 8, 19, 200*16, imus_[IMU_BODY], imus_[IMU_LEG_L_LEG], -30, 15), // left
          ShoulderMotor(5, 9, 18, 200*16, imus_[IMU_BODY], imus_[IMU_LEG_R_LEG], -30, 15)  // right
      },
      motor_ptrs_{
          &motors_.middleLeg,
          &motors_.head,
          &motors_.shoulderLeft,
          &motors_.shoulderRight
      }
{
}

void SerialProcessor::setup() {
    for (size_t i = 0; i < MOTOR_COUNT; ++i) {
        motor_ptrs_[i]->setup();
        motor_ptrs_[i]->setEnabled(false);
    }

    /* Sensor Voting */
    sensorVoting_.setup();

    // Only head motor active for now
    // if (motor_allowed_[1]) {
    //     motors_.head.setEnabled(true);
    //     motors_.head.homing();
    // }

    _resetParser();
}

void SerialProcessor::_resetParser() {
    index_ = 0;
    expected_size_ = 0;
    active_sof_ = 0;
}

void SerialProcessor::process() {
    while (Serial.available() > 0) {
        const uint8_t b = static_cast<uint8_t>(Serial.read());

        ++serialByteCount_;
 
        // Waiting for SOF
        if (active_sof_ == 0) {
            if (b == MOTOR_SOF) {
                ++motorSofCount_;
                active_sof_ = MOTOR_SOF;
                expected_size_ = MOTOR_FRAME_SIZE;
                index_ = 0;
            } else if (b == IMU_SOF) {
                ++imuSofCount_;
                active_sof_ = IMU_SOF;
                expected_size_ = IMU_FRAME_SIZE;
                index_ = 0;
            } else {
                // Ignore junk until a valid SOF arrives
            }
            continue;
        }

        // Collect payload bytes
        if (index_ < buffer_.size()) {
            buffer_[index_] = b;
            ++index_;
        } else {
            // Should never happen, but recover cleanly
            _resetParser();
            continue;
        }

        // Frame complete
        if (index_ == expected_size_) {
            if (active_sof_ == MOTOR_SOF) {
                _handleMotorFrame();
            } else if (active_sof_ == IMU_SOF) {
                _handleImuFrame();
            }

            _resetParser();
        }
    }
}

void SerialProcessor::updateMotors() {
    //motors_.shoulderLeft.tryHoming();
    //motors_.shoulderRight.tryHoming();
    // for (size_t i = 0; i < MOTOR_COUNT; ++i) {
    //     if (!motor_allowed_[i]) {
    //         _stopMotorForSafety(i);
    //     }

    //     motor_ptrs_[i]->update();
    // }
    sensorVoting_.update();
    // Temporary analog sensor calibration output
static uint32_t lastCalibrationPrint = 0;
const uint32_t now = millis();

if (now - lastCalibrationPrint >= 1000U) {
    lastCalibrationPrint = now;

    char msg[128];

    snprintf(msg, sizeof(msg),
             "Left: Raw=%u Angle=%.2f | Right: Raw=%u Angle=%.2f",
             static_cast<unsigned>(shoulderPotLeft_.getRawValue()),
             shoulderPotLeft_.getAngle(),
             static_cast<unsigned>(shoulderPotRight_.getRawValue()),
             shoulderPotRight_.getAngle());

    sendLog(pico_protocol::Level::Info, msg);
}
    _sendVotedAngles();
    _reportSensorFailures();
}

void SerialProcessor::_stopMotorForSafety(size_t motorIndex) {
    MotorBase* motor = motor_ptrs_[motorIndex];
    motor->setEnabled(false);
    motor->setTargetVelocity(0);

    // Only HeadMotor has angle/velocity mode switching
    if (motorIndex == 0) {
        motors_.middleLeg.setAngleMode(false);
    } else if (motorIndex == 1) {
        motors_.head.setAngleMode(false);
    }
}

void SerialProcessor::_handleMotorFrame() {
    const uint32_t control =
        static_cast<uint32_t>(buffer_[0]) |
        (static_cast<uint32_t>(buffer_[1]) << 8) |
        (static_cast<uint32_t>(buffer_[2]) << 16) |
        (static_cast<uint32_t>(buffer_[3]) << 24);

    // 4 motors are handled on the Pico
    for (size_t i = 0; i < MOTOR_COUNT; ++i) {
        MotorBase* motor = motor_ptrs_[i];

        // Safety lock for development-disabled motors
        if (!motor_allowed_[i]) {
            _stopMotorForSafety(i);
            continue;
        }

        const uint32_t bits = (control >> (i * 4)) & 0x0F;

        const bool enable       = (bits & (1U << 0)) != 0;
        const bool direction    = (bits & (1U << 1)) != 0;
        const bool angle_set    = (bits & (1U << 2)) != 0;
        const bool velocity_set = (bits & (1U << 3)) != 0;

        motor->setEnabled(enable);
        motor->setDirection(direction);

        const size_t off = 4 + (i * 5);

        float angle = 0.0f;
        std::memcpy(&angle, &buffer_[off], sizeof(float));

        uint8_t velocity = buffer_[off + 4];
        if (velocity > 100) {
            velocity = 100;
        }

        // HeadMotor supports angle mode / velocity mode
        if (i == 1) {
            HeadMotor* hm = &motors_.head;

            if (angle_set) {
                hm->setAngleMode(true);
                hm->setTargetAngle(angle);

                if (velocity_set) {
                    hm->setTargetVelocity(velocity);
                } else {
                    hm->setTargetVelocity(50);
                }
            } else if (velocity_set) {
                hm->setAngleMode(false);
                hm->setTargetVelocity(velocity);
            } 
        }
        // Shoulders are always angle-controlled
        else if (i == 2 || i==3) {
            ShoulderMotor* sm = (i == 2) ? &motors_.shoulderLeft
                                         : &motors_.shoulderRight;

            if (angle_set && sm->isHomed() && !sm->isMoving()) {

                if (!sm->angleConsistent()) {
                    sm->setTargetVelocity(0);
                    continue;
                }

                if (angle<=sm->getMinAngle()) angle = sm->getMinAngle();
                if (angle>=sm->getMaxAngle()) angle = sm->getMaxAngle();
                sm->setTargetAngle(angle);

                if (velocity_set) {
                    sm->setTargetVelocity(velocity);
                } else {
                    sm->setTargetVelocity(50);
                }
            } 
            else if (sm->isHomed() && !sm->isMoving()) {
                // velocity-only makes no sense for shoulders
                sm->setTargetVelocity(0);
            }
        }
    }
}

void SerialProcessor::_handleImuFrame() {
    // Frame layout:
    // 6 IMUs, each 10 bytes:
    // int16 ax, int16 ay, int16 az, uint32 ts_ms
    ++imuFrameCount_;

    for (size_t i = 0; i < IMU_COUNT; ++i) {
        const size_t off = i * 10;

        const int16_t accel_x = static_cast<int16_t>(
            static_cast<uint16_t>(buffer_[off + 0]) |
            (static_cast<uint16_t>(buffer_[off + 1]) << 8));

        const int16_t accel_y = static_cast<int16_t>(
            static_cast<uint16_t>(buffer_[off + 2]) |
            (static_cast<uint16_t>(buffer_[off + 3]) << 8));

        const int16_t accel_z = static_cast<int16_t>(
            static_cast<uint16_t>(buffer_[off + 4]) |
            (static_cast<uint16_t>(buffer_[off + 5]) << 8));

        const uint32_t ts_ms =
            static_cast<uint32_t>(buffer_[off + 6]) |
            (static_cast<uint32_t>(buffer_[off + 7]) << 8) |
            (static_cast<uint32_t>(buffer_[off + 8]) << 16) |
            (static_cast<uint32_t>(buffer_[off + 9]) << 24);

        // ts_ms == 0 means invalid / missing / stale
        imus_[i].setData(accel_x, accel_y, accel_z, ts_ms);
    }
}

bool SerialProcessor::_writePacket(
    const uint8_t* data, size_t size) {

    if (size == 0) return false;

    if (Serial.availableForWrite() < static_cast<int>(size))
        return false;

    return Serial.write(data, size) == size;
}

void SerialProcessor::_sendVotedAngles() {
    static uint32_t lastSend = 0;
    static uint16_t sequence = 0;

    const uint32_t now = millis();

    if (now - lastSend < VOTED_SEND_PERIOD_MS) return;
    lastSend = now;

    pico_protocol::VotedAngles frame{};
    frame.sequence = sequence++;

    for (size_t i = 0; i < pico_protocol::ANGLE_COUNT; ++i) {
        const auto id = static_cast<SensorVoting::Angle>(i);

        if (sensorVoting_.isValid(id)) {
            frame.valid_mask |= static_cast<uint8_t>(1U << i);
            frame.angles[i] = sensorVoting_.getAngle(id);
        }
    }

    uint8_t payload[pico_protocol::VOTED_ANGLES_BYTES];
    uint8_t wire[pico_protocol::MAX_FRAME_BYTES];

    if (!frame.serialize(payload, sizeof(payload))) return;

    const size_t size = pico_protocol::encode(
        pico_protocol::Type::VotedAngles,
        payload,
        sizeof(payload),
        wire,
        sizeof(wire)
    );

    _writePacket(wire, size);
}

bool SerialProcessor::sendLog(
    pico_protocol::Level level, const char* text) {

    uint8_t wire[pico_protocol::MAX_FRAME_BYTES];

    const size_t size = pico_protocol::encode_log(
        level,
        text,
        std::strlen(text),
        wire,
        sizeof(wire)
    );

    return _writePacket(wire, size);
}

void SerialProcessor::_reportSensorFailures() {
    using Angle = SensorVoting::Angle;
    using Source = SensorVoting::Source;
    using State = SensorVoting::State;

    static struct {
        Angle angle;
        Source source;
        const char* message;
        bool reported;
    } sensors[] = {
        {Angle::ShoulderLeft, Source::Analog, "Left analog", false},
        {Angle::ShoulderLeft, Source::MPU,    "Left shoulder MPU", false},
        {Angle::ShoulderRight, Source::Analog, "Right analog", false},
        {Angle::ShoulderRight, Source::MPU,    "Right shoulder MPU", false},
        {Angle::FootLeft, Source::MPU,  "Left foot MPU", false},
        {Angle::FootRight, Source::MPU, "Right foot MPU", false},
        {Angle::Head, Source::MPU,     "Head MPU", false}
    };

    for (auto& sensor : sensors) {
        const auto status = sensorVoting_.getStatus(
            sensor.angle, sensor.source);

        // Allow another notification after successful recovery.
        if (status.state == State::Valid) {
            sensor.reported = false;
            continue;
        }

        // Do not repeatedly log unsuccessful recovery attempts.
        if (status.state == State::Recovering ||
            sensor.reported) continue;

        const bool hardFail = status.state == State::HardFailed;

        char msg[128];

        snprintf(msg, sizeof(msg),
                "%s: %s | Fault=%u | Failures=%u",
                sensor.message,
                hardFail ? "Hard fail" : "Invalid",
                static_cast<unsigned>(status.fault),
                static_cast<unsigned>(status.failCount));

        sensor.reported = sendLog(
            hardFail ? pico_protocol::Level::Error
                    : pico_protocol::Level::Warn,
            msg);
    }
}