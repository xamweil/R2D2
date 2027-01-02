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
        ShoulderMotor(4, 8, 19, 200 * 16, false), // Left
        ShoulderMotor(5, 9, 18, 200 * 16, true)   // Right
      },
    shoulderController_{
          motors_.shoulderLeft,
          motors_.shoulderRight,
          sensorVoting_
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

    shoulderController_.update(motor_allowed_[2] && motor_allowed_[3]);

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

    sensorVoting_.update();
    // Temporary left analog sensor fault diagnostics.
    {
        static uint16_t lastFailures = 0;
        static uint16_t previousRaw = 0;
        static float previousAngle = 0.0f;
        static uint32_t previousMs = 0;

        const uint16_t raw = shoulderPotLeft_.getRawValue();
        const float angle = shoulderPotLeft_.getAngle();
        const uint32_t now = millis();

        const auto status = sensorVoting_.getStatus(
            SensorVoting::Angle::ShoulderLeft,
            SensorVoting::Source::Analog);

        if (status.failCount > lastFailures &&
            status.fault == SensorVoting::Fault::Change) {

            char msg[128];

            snprintf(msg, sizeof(msg),
                "Left analog: Raw=%u->%u Angle=%.2f->%.2f "
                "Delta=%.2f dt=%lums",
                static_cast<unsigned>(previousRaw),
                static_cast<unsigned>(raw),
                previousAngle,
                angle,
                fabsf(angle - previousAngle),
                static_cast<unsigned long>(now - previousMs));

            sendLog(pico_protocol::Level::Warn, msg);
        }

        lastFailures = status.failCount;
        previousRaw = raw;
        previousAngle = angle;
        previousMs = now;
    }
    /* ====== END printout ==== */

    shoulderController_.update(motor_allowed_[2] &&
                               motor_allowed_[3]);

    // Head and middle leg
    for (size_t i = 0; i < 2; ++i) {
        if (!motor_allowed_[i]) continue;

        motor_ptrs_[i]->update();
    }

    // START: Temporary analog sensor calibration output
    static uint32_t lastCalibrationPrint = 0;
    const uint32_t now = millis();

    if (now - lastCalibrationPrint >= 1000U) {
        lastCalibrationPrint = now;

        char msg[128];

        using Angle = SensorVoting::Angle;
        using Source = SensorVoting::Source;

        const auto left = sensorVoting_.getStatus(
            Angle::ShoulderLeft, Source::Analog);

        const auto right = sensorVoting_.getStatus(
            Angle::ShoulderRight, Source::Analog);

        snprintf(msg, sizeof(msg),
            "Analog L: State=%u Fault=%u Failures=%u | "
            "R: State=%u Fault=%u Failures=%u",
            static_cast<unsigned>(left.state),
            static_cast<unsigned>(left.fault),
            static_cast<unsigned>(left.failCount),
            static_cast<unsigned>(right.state),
            static_cast<unsigned>(right.fault),
            static_cast<unsigned>(right.failCount));

        sendLog(pico_protocol::Level::Info, msg);

        snprintf(msg, sizeof(msg),
            "Left: Raw=%u Angle=%.2f | Right: Raw=%u Angle=%.2f",
            static_cast<unsigned>(shoulderPotLeft_.getRawValue()),
            shoulderPotLeft_.getAngle(),
            static_cast<unsigned>(shoulderPotRight_.getRawValue()),
            shoulderPotRight_.getAngle());

        sendLog(pico_protocol::Level::Info, msg);
    }
    // END: Temporary analog sensor calibration output

    _sendVotedAngles();
    _reportSensorFailures();
    _reportShoulderState();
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

    /* 4 motors are handled on the Pico, but only head and middle leg are directly updated. 
     * Shoulder managed by Shoulder controller
     * TODO: Think of something that makes it one list to iterate over again..
    */
    for (size_t i = 0; i < MOTOR_COUNT - 2; ++i) {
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
    }
    ShoulderController::Command commands[2]{};

    for (size_t side = 0; side < 2; ++side) {
        const size_t i = side + 2;
        const uint32_t bits = (control >> (i * 4)) & 0x0F;
        const size_t off = 4 + i * 5;

        auto& cmd = commands[side];

        cmd.enabled = (bits & (1U << 0)) != 0;
        cmd.angleSet = (bits & (1U << 2)) != 0;
        cmd.velocitySet = (bits & (1U << 3)) != 0;

        std::memcpy(&cmd.angle, &buffer_[off], sizeof(cmd.angle));
        cmd.velocity = buffer_[off + 4];
    }

    shoulderController_.setCommand(commands[0], commands[1]);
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

/* ======== Everything below is debugging only ===========*/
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

void SerialProcessor::_reportShoulderState() {
    using State = ShoulderController::State;
    using Fault = ShoulderController::Fault;

    static State lastState = State::Disabled;
    static Fault lastFault = Fault::None;

    const auto state = shoulderController_.getState();
    const auto fault = shoulderController_.getFault();

    if (state != lastState || fault != lastFault) {

        const auto level =
            state == State::HardFailed ? pico_protocol::Level::Error :
            state == State::Passivated ? pico_protocol::Level::Warn :
                                        pico_protocol::Level::Info;

        char msg[128];

        const float left = sensorVoting_.getAngle(
            SensorVoting::Angle::ShoulderLeft);

        const float right = sensorVoting_.getAngle(
            SensorVoting::Angle::ShoulderRight);

        snprintf(msg, sizeof(msg),
            "Shoulders: %s | Reason: %s | L=%.2f R=%.2f Diff=%.2f",
            ShoulderController::stateName(state),
            ShoulderController::faultName(fault),
            left, right, fabsf(left - right));

        if (sendLog(level, msg)) {
            lastState = state;
            lastFault = fault;
        }
    }

    // Report rejected movement commands.
    static const char* lastCommandFault = nullptr;
    const char* commandFault = shoulderController_.getCommandFault();

    if (!commandFault) {
        lastCommandFault = nullptr;
    } else if (commandFault != lastCommandFault &&
               sendLog(pico_protocol::Level::Warn, commandFault)) {
        lastCommandFault = commandFault;
    }
}