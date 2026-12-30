#pragma once

#include "MotorBase.h"
#include "HeadMotor.h"
#include "ShoulderMotor.h"
#include "MiddleLegMotor.h"
#include "MPUData.h"
#include "AnglePotentiometer.h"
#include "SensorVoting.h"
#include "pico_protocol.h"

#include <array>
#include <cstddef>
#include <cstdint>

#define VOTED_SEND_PERIOD_MS 20U

#define SHOULDER_L_POS_0 2006
#define SHOULDER_L_POS_1 1592
#define SHOULDER_R_POS_0 2006
#define SHOULDER_R_POS_1 1592
struct Motors
{
    // Order matches motor index mapping:
    // 0 = middleLeg
    // 1 = head
    // 2 = shoulderLeft
    // 3 = shoulderRight
    MiddleLegMotor middleLeg;
    HeadMotor head;
    ShoulderMotor shoulderLeft;
    ShoulderMotor shoulderRight;
};

class SerialProcessor {
    public:
        static constexpr size_t MOTOR_COUNT = 4;
        static constexpr size_t IMU_COUNT = 6;

        static constexpr uint8_t MOTOR_SOF = 0xAA;
        static constexpr uint8_t IMU_SOF   = 0xAB;

        static constexpr size_t MOTOR_FRAME_SIZE = 34;  // payload only, after SOF
        static constexpr size_t IMU_FRAME_SIZE   = 60;  // 6 * (ax, ay, az, ts_ms) = 6 * 10
        static constexpr size_t MAX_FRAME_SIZE   = IMU_FRAME_SIZE;

        uint32_t imuSofCount_ = 0;
        uint32_t imuFrameCount_ = 0;
        uint32_t serialByteCount_ = 0;
        uint32_t motorSofCount_ = 0;

        enum ImuIndex : size_t {
        IMU_HEAD = 0,
        IMU_BODY = 1,
        IMU_LEG_L_FOOT = 2,
        IMU_LEG_L_LEG  = 3,
        IMU_LEG_R_FOOT = 4,
        IMU_LEG_R_LEG  = 5,
    };

        SerialProcessor();

        void setup();
        void process();
        void updateMotors();
        bool sendLog(pico_protocol::Level level, const char* text);

    private:
        std::array<uint8_t, MAX_FRAME_SIZE> buffer_{};
        size_t index_ = 0;
        size_t expected_size_ = 0;
        uint8_t active_sof_ = 0;

        std::array<MPUData, IMU_COUNT> imus_{};
        
        AnglePotentiometer shoulderPotLeft_{26, SHOULDER_L_POS_0, SHOULDER_L_POS_1};
        AnglePotentiometer shoulderPotRight_{27, SHOULDER_R_POS_0, SHOULDER_R_POS_1};
        
        SensorVoting sensorVoting_;
        Motors motors_;
        std::array<MotorBase*, MOTOR_COUNT> motor_ptrs_{};

        // Safety mask for development
        std::array<bool, MOTOR_COUNT> motor_allowed_ = {
<<<<<<< HEAD
            true,  // middle leg
            true,   // head
            true,  // shoulder_l
            true,  // shoulder_r
=======
            false,  // mid
            false,   // head
            false,  // shoulder_l
            false,  // shoulder_r
>>>>>>> refactor/motorControlPico
        };

        void _resetParser();
        void _stopMotorForSafety(size_t motorIndex);

        void _handleMotorFrame();
        void _handleImuFrame();
<<<<<<< HEAD
};
=======

        void _sendVotedAngles();
        void _reportSensorFailures();
        bool _writePacket(const uint8_t* data, size_t size);
};
>>>>>>> refactor/motorControlPico
