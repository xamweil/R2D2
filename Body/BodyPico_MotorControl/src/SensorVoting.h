#ifndef SENSOR_VOTING_H
#define SENSOR_VOTING_H

#include "AnglePotentiometer.h"
#include "MPUData.h"

#include <stddef.h>
#include <stdint.h>

#define VOTED_SEND_PERIOD_MS 20U

#define ADC_RESOLUTION_BITS         12
#define ADC_RAW_MIN                 0U
#define ADC_RAW_MAX                 ((1U << ADC_RESOLUTION_BITS) - 1U)

#define MPU_MIN_YZ_PROJECTION_RATIO 0.15f
#define MPU_MIN_YZ_PROJECTION_SQ    (MPU_MIN_YZ_PROJECTION_RATIO * MPU_MIN_YZ_PROJECTION_RATIO)

#define DEGREES_PER_REVOLUTION      360.0f
#define MS_TO_SECONDS               0.001f

#define FAIL_COUNTER_DECAY_MS 5000U

struct SensorLimits {
    float minAngle;
    float maxAngle;
    float maxRate;              // degrees/second
    float changeAllowance;      // degrees, between two samples
    uint32_t maxAgeMs;
    uint32_t recoveryMs;
    uint16_t maxFailures;
};

class SensorVoting {
public:
    enum class Angle : uint8_t {
        ShoulderLeft  = 0,
        ShoulderRight = 1,
        FootLeft      = 2,
        FootRight     = 3,
        Head          = 4, // Head = tilt, not yaw
        Count         = 5
    };

    enum class Source : uint8_t {
        None   = 0,
        Analog = 1,
        MPU    = 2
    };

    enum class State : uint8_t {
        Invalid    = 0,
        Recovering = 1,
        Valid      = 2,
        HardFailed = 3
    };

    enum class Fault : uint8_t {
        None          = 0,
        NoData        = 1,
        Timeout       = 2,
        Position      = 3,
        Change        = 4,
        Configuration = 5,
        MpuGeometry   = 6,
        MpuSkew       = 7
    };

    struct Inputs {
        const MPUData& body;
        const MPUData& shoulderLeft;
        const MPUData& shoulderRight;
        const MPUData& footLeft;
        const MPUData& footRight;
        const MPUData& head;
        AnglePotentiometer& shoulderPotLeft;
        AnglePotentiometer& shoulderPotRight;
    };

    struct MpuConfig {
        SensorLimits limits;
        float offsetDeg = 0.0f;
        bool invert = false;
    };

    // Independently configurable limits for all seven sources.
    struct Config {
        SensorLimits shoulderLeftAnalog {-45, 10, 75, 3, 500, 500, 5};
        SensorLimits shoulderRightAnalog{-45, 10, 75, 3, 500, 500, 5};
        MpuConfig shoulderLeftMpu {{-45, 10, 75, 10, 500, 500, 5}};
        MpuConfig shoulderRightMpu{{-45, 10, 75, 10, 500, 500, 5}};
        MpuConfig footLeftMpu {{-90, 90, 180, 10, 500, 500, 5}};
        MpuConfig footRightMpu{{-90, 90, 180, 10, 500, 500, 5}};
        MpuConfig headMpu     {{-90, 90, 180, 10, 500, 500, 5}};
        uint32_t maxMpuSkewMs = 100;
    };

    struct Status {
        State state = State::Invalid;
        Fault fault = Fault::NoData;
        uint16_t failCount = 0;
    };

    explicit SensorVoting(const Inputs& inputs);
    SensorVoting(const Inputs& inputs, const Config& config);
    SensorVoting(const SensorVoting&) = delete;
    SensorVoting& operator=(const SensorVoting&) = delete;

    void setup(); 
    void update();

    float getAngle(Angle angle) const; // NAN when invalid
    bool isValid(Angle angle) const;
    Source getSelectedSource(Angle angle) const;
    Status getStatus(Angle angle, Source source) const;

private:
    struct Signal {
        AnglePotentiometer* analog;
        const MPUData* mpu;
        SensorLimits limits;
        float offsetDeg = 0.0f;
        bool invert = false;

        Status status{};
        float angle = 0.0f;
        uint32_t sampleMs = 0;
        bool available = false;
        bool newSample = false;
        Fault inputFault = Fault::NoData;
        bool hasPrevious = false;
        float previousAngle = 0.0f;
        uint32_t previousMs = 0;
        uint32_t recoveryStartMs = 0;
        uint32_t lastBodyTs = 0;
        uint32_t lastMpuTs = 0;
        uint32_t lastDecayMs = 0;
    };

    struct Channel {
        Signal* sources[2]; // highest priority first; nullptr if unused
        Signal* selected = nullptr;
    };

    static constexpr size_t ANGLE_COUNT = static_cast<size_t>(Angle::Count);
    const MPUData& _body;
    const uint32_t _maxMpuSkewMs;
    enum SignalIndex : size_t {
        LEFT_ANALOG    = 0,
        LEFT_MPU       = 1,
        RIGHT_ANALOG   = 2,
        RIGHT_MPU      = 3,
        FOOT_LEFT_MPU  = 4,
        FOOT_RIGHT_MPU = 5,
        HEAD_MPU       = 6,
        SIGNAL_COUNT   = 7
    };
    Signal _signals[SIGNAL_COUNT];
    Channel _channels[ANGLE_COUNT];

    void _readAnalog(Signal& signal, uint32_t now);
    void _readMpu(Signal& signal, uint32_t now);
    void _setData(Signal& signal, float angle, uint32_t sampleMs);
    void _invalidate(Signal& signal, Fault fault);

    bool _checkConfig(const Signal& signal) const;
    bool _checkTiming(const Signal& signal, uint32_t now) const;
    bool _checkPosition(const Signal& signal) const;
    bool _checkChange(const Signal& signal) const;
    void _checkSignal(Signal& signal, uint32_t now);
    void _fail(Signal& signal, Fault fault);
    const Signal* _selected(Angle angle) const;
    static Source _source(const Signal& signal);
};

#endif
