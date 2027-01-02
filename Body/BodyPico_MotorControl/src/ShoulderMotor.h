#ifndef SHOULDER_MOTOR_H
#define SHOULDER_MOTOR_H

#include "MotorBase.h"
#include "SensorVoting.h"

#define SHOULDER_MIN_ANGLE_DEG          (-35.0f) /* Minimum target angle */
#define SHOULDER_MAX_ANGLE_DEG          5.0f     /* Maximum target angle */
#define SHOULDER_COMMAND_MARGIN_DEG     0.1f     /* Tolerance outside command boundaries */
#define SHOULDER_COMMAND_MATCH_DEG      0.5f     /* Max difference between shoulder setpoints */
#define SHOULDER_POSITION_MARGIN_DEG    2.0f     /* Tolerance outside measured position boundaries */
#define SHOULDER_HOLD_ANGLE_DEG          (-5.0f)  /* Holding torque required below this angle */
#define SHOULDER_ANALOG_JITTER_DEG       1.0f     /* Expected analog sensor jitter */
#define SHOULDER_MPU_JITTER_DEG          5.0f     /* Expected MPU sensor jitter */
#define SHOULDER_TARGET_JITTER_FACTOR   2.0f     /* Sensor jitter multiplier for target tolerance */
#define SHOULDER_MAX_SYNC_DIFF_DEG      8.0f     /* Max shoulder position difference during normal movement */
#define SHOULDER_PASSIVE_REARM_DIFF_DEG  6.0f   /* Lower threshold for returning to Stationary */
#define SHOULDER_PASSIVE_REARM_STABLE_MS 500U   /* Duration continuously below or equal to the lower threshold*/
#define SHOULDER_RECOVERY_TOLERANCE_DEG 2.0f     /* Max remaining difference for successful recovery */
#define SHOULDER_MAX_RECOVERY_DIFF_DEG  12.0f     /* Max shoulder position difference allowed for recovery */
#define SHOULDER_LEADER_DRIFT_DEG       2.0f     /* Max movement of the stationary leading leg during recovery */
#define SHOULDER_UPDATE_MS              10U      /* Frequency ramp update interval */
#define SHOULDER_STUCK_MS               5000U    /* Max duration without sufficient measured movement */
#define SHOULDER_RECOVERY_WAIT_MS       500U     /* Waiting time before attempting recovery */
#define SHOULDER_RECOVERY_TIMEOUT_MS    5000U    /* Max duration of active recovery */
#define SHOULDER_DEFAULT_VELOCITY       50U      /* Default requested velocity in percent (Is overruled by SHOULDER_MAX_VELOCITY) */
#define SHOULDER_MAX_VELOCITY           20U      /* Max permitted normal velocity in percent */
#define SHOULDER_RECOVERY_VELOCITY      10U      /* Max permitted recovery velocity in percent */
#define SHOULDER_TRANSMISSION_RATIO     10.0f    /* Mechanical gear reduction ratio */

// One actuator. Only the shared controller may request shoulder movement.
class ShoulderMotor : public MotorBase {
public:
    ShoulderMotor(uint8_t enablePin, uint8_t pulsePin,
              uint8_t directionPin, int32_t stepsPerRev,
              bool directionInverted = false);
    void setup() override;
    void update() override;

private:
    friend class ShoulderController;
    bool _directionInverted = false;
    void _stop(bool hold);
    void _drive(bool increasing, uint8_t velocity);
};

class ShoulderController {
public:
    enum class State : uint8_t {
        Disabled    = 0,
        StartUp     = 1,
        Stationary  = 2,
        Moving      = 3,
        Passivated  = 4,
        Recovery    = 5,
        HardFailed  = 6
    };

    enum class Fault : uint8_t {
        None           = 0,
        SensorInvalid  = 1,
        SensorHardFail = 2,
        SourceChanged  = 3,
        Position       = 4,
        Unsynchronized = 5,
        LegStuck       = 6,
        CommandStopped = 7,
        RecoveryLimit  = 8
    };

    struct Command {
        bool enabled;
        bool angleSet;
        bool velocitySet;
        float angle;
        uint8_t velocity;
    };

    ShoulderController(ShoulderMotor& left, ShoulderMotor& right,
                       const SensorVoting& voting);

    // Call once per motor frame, not once per individual shoulder.
    void setCommand(const Command& left, const Command& right);

    // Call after SensorVoting::update(). Both allow flags must be true.
    void update(bool allowed);

    State getState() const { return _state; }
    Fault getFault() const { return _fault; }
    float getTargetAngle() const { return _targetAngle; }
    const char* getCommandFault() const { return _commandFault; }
    static const char* stateName(State state);
    static const char* faultName(Fault fault);

private:
    using Angle = SensorVoting::Angle;
    using Source = SensorVoting::Source;

    ShoulderMotor* _motors[2];
    const SensorVoting& _voting;
    const Angle _angles[2] = {Angle::ShoulderLeft, Angle::ShoulderRight};
    Source _sources[2] = {Source::None, Source::None};
    float _position[2] = {};
    float _progressPosition[2] = {};
    uint32_t _progressMs[2] = {};

    bool _passiveRearmTracking = false;
    uint32_t _passiveRearmSinceMs = 0;
    State _state = State::Disabled;
    Fault _fault = Fault::None;
    bool _hardFailed = false;
    bool _targetActive = false;
    bool _holdRequested = false;
    bool _increasing = false;
    bool _canAlign = false;
    uint8_t _lagging = 0;
    float _recoveryTarget = 0.0f;
    float _targetAngle = 0.0f;
    uint8_t _velocity = 0;
    uint32_t _stateSinceMs = 0;
    uint32_t _lastTickMs = 0;

    Command _lastCommand[2]{};
    bool _commandSeen = false;
    const char* _commandFault = nullptr;

    void _setState(State state, Fault fault, uint32_t now);
    void _stopBoth(bool hold);
    void _stationary(uint32_t now, bool capturePosition);
    void _passivate(Fault fault, uint32_t now, bool allowAlignment);
    void _hardFail(Fault fault, uint32_t now);
    bool _readPositions(bool& sourceChanged);
    bool _sensorHardFailed() const;
    bool _positionAllowed() const;
    bool _directionAllowed(size_t i, bool increasing) const;
    bool _holdRequired() const;
    float _jitter(size_t i) const;
    void _startProgress(uint32_t now);
    bool _stuck(size_t i, uint32_t now);
    void _recover(uint32_t now, bool tick);
    void _move(uint32_t now, bool tick);
    static bool _sameCommand(const Command& a, const Command& b);
};

#endif
