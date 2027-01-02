#include "ShoulderMotor.h"

ShoulderMotor::ShoulderMotor(uint8_t enablePin,
                             uint8_t pulsePin,
                             uint8_t directionPin,
                             int32_t stepsPerRev,
                             bool directionInverted)
    : MotorBase(enablePin, pulsePin, directionPin,
                stepsPerRev, SHOULDER_TRANSMISSION_RATIO),
      _directionInverted(directionInverted)
{
    _direction = _directionInverted;
}

void ShoulderMotor::setup() {
    _setupBase();
}

void ShoulderMotor::update() {
    _applyMotorState(true); // Holding torque even without step pulses.
}

void ShoulderMotor::_stop(bool hold) {
    if (_frequency == 0 && _enabled == hold) return;
    _frequency = 0;
    _targetVelocity = 0;
    _enabled = hold;
    update();
}

void ShoulderMotor::_drive(bool increasing, uint8_t velocity) {

    // Convert logical movement direction to electrical DIR polarity.
    const bool motorDirection = increasing ^ _directionInverted;

    // Direction must only change after stopping.
    if (_frequency != 0 && _direction != motorDirection) {
        _stop(true);
        return;
    }

    _enabled = true;
    _direction = motorDirection;
    _targetVelocity = velocity;

    _rampFrequencyTo(_velocityToFrequency(velocity));

    update();
}

// Shared shoulder state machine

ShoulderController::ShoulderController(ShoulderMotor& left, ShoulderMotor& right,
                                       const SensorVoting& voting)
    : _motors{&left, &right}, _voting(voting) {}

void ShoulderController::_setState(State state, Fault fault, uint32_t now) {
    _state = state;
    _fault = fault;
    _stateSinceMs = now;
    _passiveRearmTracking = false;
}

void ShoulderController::_stopBoth(bool hold) {
    for (auto* motor : _motors) motor->_stop(hold);
}

bool ShoulderController::_holdRequired() const {
    return _holdRequested || _position[0] < SHOULDER_HOLD_ANGLE_DEG ||
                            _position[1] < SHOULDER_HOLD_ANGLE_DEG;
}

void ShoulderController::_stationary(uint32_t now, bool capturePosition) {
    _targetActive = false;
    _canAlign = false;
    if (capturePosition) _targetAngle = (_position[0] + _position[1]) * 0.5f;
    for (auto* motor : _motors) motor->_targetAngle = _targetAngle; // Signed.
    _stopBoth(_holdRequired());
    _setState(State::Stationary, Fault::None, now);
}

void ShoulderController::_passivate(Fault fault, uint32_t now, bool allowAlignment) {
    if (_state == State::Moving) {
        _canAlign = allowAlignment && _motors[0]->_frequency != 0 &&
                                     _motors[1]->_frequency != 0;
    } else if (_state == State::Recovery || !allowAlignment) _canAlign = false;
    _targetActive = false;  // Never resume the interrupted target.
    _stopBoth(true);
    _setState(State::Passivated, fault, now);
}

void ShoulderController::_hardFail(Fault fault, uint32_t now) {
    _hardFailed = true;
    _canAlign = false;
    _targetActive = false;
    _stopBoth(true);
    _setState(State::HardFailed, fault, now);
}

bool ShoulderController::_readPositions(bool& sourceChanged) {
    for (size_t i = 0; i < 2; ++i) {
        if (!_voting.isValid(_angles[i]) ||
            !isfinite(_voting.getAngle(_angles[i]))) return false;
    }
    for (size_t i = 0; i < 2; ++i) {
        const auto source = _voting.getSelectedSource(_angles[i]);
        sourceChanged |= _sources[i] != Source::None && _sources[i] != source;
        _sources[i] = source;
        _position[i] = _voting.getAngle(_angles[i]);
        _motors[i]->_currentAngle = _position[i];
    }
    return true;
}

bool ShoulderController::_sensorHardFailed() const {
    using SensorState = SensorVoting::State;
    for (const auto angle : _angles) {
        if (_voting.getStatus(angle, Source::Analog).state == SensorState::HardFailed &&
            _voting.getStatus(angle, Source::MPU).state == SensorState::HardFailed)
            return true;
    }
    return false;
}

bool ShoulderController::_positionAllowed() const {
    for (float angle : _position) {
        if (angle < SHOULDER_MIN_ANGLE_DEG - SHOULDER_POSITION_MARGIN_DEG ||
            angle > SHOULDER_MAX_ANGLE_DEG + SHOULDER_POSITION_MARGIN_DEG)
            return false;
    }
    return true;
}

bool ShoulderController::_directionAllowed(size_t i, bool increasing) const {
    return increasing ? _position[i] < SHOULDER_MAX_ANGLE_DEG :
                        _position[i] > SHOULDER_MIN_ANGLE_DEG;
}

float ShoulderController::_jitter(size_t i) const {
    return _sources[i] == Source::Analog ? SHOULDER_ANALOG_JITTER_DEG :
                                          SHOULDER_MPU_JITTER_DEG;
}

void ShoulderController::_startProgress(uint32_t now) {
    for (size_t i = 0; i < 2; ++i) {
        _progressPosition[i] = _position[i];
        _progressMs[i] = now;
    }
}

bool ShoulderController::_stuck(size_t i, uint32_t now) {
    const float progress = (_position[i] - _progressPosition[i]) *
                           (_increasing ? 1.0f : -1.0f);
    if (progress >= _jitter(i)) {
        _progressPosition[i] = _position[i];
        _progressMs[i] = now;
    }
    return now - _progressMs[i] >= SHOULDER_STUCK_MS;
}

bool ShoulderController::_sameCommand(const Command& a, const Command& b) {
    if (a.enabled != b.enabled) return false;
    if (!a.enabled) return true;
    return a.angleSet == b.angleSet && a.velocitySet == b.velocitySet &&
           (!a.angleSet || a.angle == b.angle || (isnan(a.angle) && isnan(b.angle))) &&
           (!a.velocitySet || a.velocity == b.velocity);
}

void ShoulderController::setCommand(const Command& left, const Command& right) {
    // Full Jetson frames contain cached values for every motor. Don't re-arm
    // an old shoulder target just because a head command arrived.
    if (_commandSeen && _sameCommand(left, _lastCommand[0]) &&
                        _sameCommand(right, _lastCommand[1])) return;
    _lastCommand[0] = left;
    _lastCommand[1] = right;
    _commandSeen = true;
    _commandFault = nullptr;
    _holdRequested = left.enabled || right.enabled;
    const uint32_t now = millis();

    if (!left.enabled || !right.enabled) {
        if (_state == State::Moving) _stationary(now, true);
        else if (_state == State::Recovery || _state == State::Passivated)
            _passivate(Fault::CommandStopped, now, false);
        _targetActive = false;
        return;
    }

    if (_state != State::Stationary && _state != State::Moving) {
        _commandFault = "Shoulders: command ignored (not ready)";
        return;
    }

    if (!left.angleSet || !right.angleSet)
        _commandFault = "Shoulders: both commands must be in angle mode";
    else if (!isfinite(left.angle) || !isfinite(right.angle) ||
             left.angle < SHOULDER_MIN_ANGLE_DEG - SHOULDER_COMMAND_MARGIN_DEG ||
             right.angle < SHOULDER_MIN_ANGLE_DEG - SHOULDER_COMMAND_MARGIN_DEG ||
             left.angle > SHOULDER_MAX_ANGLE_DEG + SHOULDER_COMMAND_MARGIN_DEG ||
             right.angle > SHOULDER_MAX_ANGLE_DEG + SHOULDER_COMMAND_MARGIN_DEG)
        _commandFault = "Shoulders: target outside allowed range";
    else if (fabsf(left.angle - right.angle) > SHOULDER_COMMAND_MATCH_DEG)
        _commandFault = "Shoulders: targets do not match";

    if (_commandFault) {
        _stationary(now, true); // A conflicting command must not leave one leg moving.
        return;
    }

    const uint8_t lv = left.velocitySet ? left.velocity : SHOULDER_DEFAULT_VELOCITY;
    const uint8_t rv = right.velocitySet ? right.velocity : SHOULDER_DEFAULT_VELOCITY;
    _velocity = lv < rv ? lv : rv;
    if (_velocity > SHOULDER_MAX_VELOCITY) _velocity = SHOULDER_MAX_VELOCITY;
    if (_state == State::Moving || _velocity == 0) _stationary(now, true);
    if (_velocity == 0) return;
    _targetAngle = fmaxf(SHOULDER_MIN_ANGLE_DEG,
                   fminf(SHOULDER_MAX_ANGLE_DEG, (left.angle + right.angle) * 0.5f));
    for (auto* motor : _motors) motor->_targetAngle = _targetAngle;
    _targetActive = true;
}

void ShoulderController::_move(uint32_t now, bool tick) {
    const float a = _targetAngle - _position[0];
    const float b = _targetAngle - _position[1];
    // Use the less accurate source's tolerance for both legs.
    const float tolerance = SHOULDER_TARGET_JITTER_FACTOR * fmaxf(_jitter(0), _jitter(1));
    if (fabsf(a) <= tolerance && fabsf(b) <= tolerance) {
        _stationary(now, false);
        return;
    }

    if (a == 0.0f || b == 0.0f || (a > 0.0f) != (b > 0.0f) ||
        (_state == State::Moving && _increasing != (a > 0.0f))) {
        _passivate(Fault::Unsynchronized, now, true);
        return;
    }

    if (_state != State::Moving) {
        _increasing = a > 0.0f;
        _startProgress(now);
        _setState(State::Moving, Fault::None, now);
    }
    for (size_t i = 0; i < 2; ++i) {
        if (!_directionAllowed(i, _increasing)) {
            _passivate(Fault::Position, now, false);
            return;
        }
        if (_stuck(i, now)) {
            _passivate(Fault::LegStuck, now, true);
            return;
        }
    }
    if (tick) for (auto* motor : _motors) motor->_drive(_increasing, _velocity);
}

void ShoulderController::_recover(uint32_t now, bool tick) {
    const float diff = fabsf(_position[0] - _position[1]);
    if (_state == State::Passivated) {
        // Passive recovery with hysteresis.
        // No motor movement is permitted here.
        if (!_canAlign) {

            if (diff > SHOULDER_PASSIVE_REARM_DIFF_DEG) {

                // The shoulders are not sufficiently aligned.
                // Restart the stability timer.
                _passiveRearmTracking = false;

                if (now - _stateSinceMs >= SHOULDER_RECOVERY_WAIT_MS &&
                    (_fault == Fault::SensorInvalid ||
                    _fault == Fault::SourceChanged ||
                    _fault == Fault::Position)) {

                    _setState(State::Passivated,
                            Fault::Unsynchronized, now);
                }

                return;
            }

            // Start measuring the continuous stability period.
            if (!_passiveRearmTracking) {
                _passiveRearmTracking = true;
                _passiveRearmSinceMs = now;
            }

            // Return to Stationary only after stable alignment.
            if (now - _passiveRearmSinceMs >=
                SHOULDER_PASSIVE_REARM_STABLE_MS) {

                _stationary(now, true);
            }

            return;
        }

        // Active recovery behavior.
        if (now - _stateSinceMs < SHOULDER_RECOVERY_WAIT_MS)
            return;

        if (diff <= SHOULDER_RECOVERY_TOLERANCE_DEG) {
            _stationary(now, true);
            return;
        }
        if (diff > SHOULDER_MAX_RECOVERY_DIFF_DEG) {
            _passivate(Fault::RecoveryLimit, now, false);
            return;
        }
        _lagging = (_increasing ? _position[0] < _position[1] :
                                  _position[0] > _position[1]) ? 0 : 1;
        _recoveryTarget = _position[1 - _lagging];
        if (_recoveryTarget < SHOULDER_MIN_ANGLE_DEG ||
            _recoveryTarget > SHOULDER_MAX_ANGLE_DEG) {
            _passivate(Fault::RecoveryLimit, now, false);
            return;
        }
        _canAlign = false; // One bounded alignment attempt per interrupted move.
        _setState(State::Recovery, Fault::None, now);
    }

    const float leader = _position[1 - _lagging];
    const float error = _recoveryTarget - _position[_lagging];
    const float directionalError = error * (_increasing ? 1.0f : -1.0f);
    if (fabsf(leader - _recoveryTarget) > SHOULDER_LEADER_DRIFT_DEG ||
        diff > SHOULDER_MAX_RECOVERY_DIFF_DEG ||
        directionalError < -SHOULDER_RECOVERY_TOLERANCE_DEG) {
        _hardFail(Fault::RecoveryLimit, now);
        return;
    }
    if (diff <= SHOULDER_RECOVERY_TOLERANCE_DEG &&
        fabsf(error) <= SHOULDER_RECOVERY_TOLERANCE_DEG) {
        _stationary(now, true);
        return;
    }
    if (now - _stateSinceMs >= SHOULDER_RECOVERY_TIMEOUT_MS ||
        !_directionAllowed(_lagging, _increasing) || directionalError <= 0.0f) {
        _hardFail(Fault::RecoveryLimit, now);
        return;
    }
    // Only the lagging side moves during recovery; the leader holds.
    _motors[1 - _lagging]->_stop(true);
    if (tick) {
        uint8_t velocity = _velocity > 1 ? _velocity / 2 : 1;
        if (velocity > SHOULDER_RECOVERY_VELOCITY) velocity = SHOULDER_RECOVERY_VELOCITY;
        _motors[_lagging]->_drive(_increasing, velocity);
    }
}

void ShoulderController::update(bool allowed) {
    const uint32_t now = millis();
    if (!allowed) {
        _stopBoth(false);
        _targetActive = false;
        _canAlign = false;
        if (!_hardFailed) _setState(State::Disabled, Fault::None, now);
        return;
    }
    if (_hardFailed) {
        _stopBoth(true);
        return;
    }
    if (_state == State::Disabled) {
        _stopBoth(true);
        _setState(State::StartUp, Fault::None, now);
    }

    bool sourceChanged = false;
    if (!_readPositions(sourceChanged)) {
        if (_sensorHardFailed()) _hardFail(Fault::SensorHardFail, now);
        else _passivate(Fault::SensorInvalid, now, true);
        return;
    }
    if (!_positionAllowed()) {
        _passivate(Fault::Position, now, false);
        return;
    }
    if (sourceChanged) {
        _passivate(Fault::SourceChanged, now, false);
        return;
    }

    // Safety checks run every loop. Only the frequency ramp is rate limited.
    const bool tick = now - _lastTickMs >= SHOULDER_UPDATE_MS;
    if (tick) _lastTickMs = now;
    const float diff = fabsf(_position[0] - _position[1]);
    if (_state == State::Passivated || _state == State::Recovery) {
        _recover(now, tick);
        return;
    }
    // At startup, remain passivated if the shoulders
    // are inside or above the hysteresis band.
    if (_state == State::StartUp &&
        diff > SHOULDER_PASSIVE_REARM_DIFF_DEG) {

        _passivate(Fault::Unsynchronized, now, false);
        return;
    }
    if (diff > SHOULDER_MAX_SYNC_DIFF_DEG) {
        _passivate(Fault::Unsynchronized, now, true);
        return;
    }
    if (_state == State::StartUp) _stationary(now, true);
    if (_targetActive) _move(now, tick);
    else _stopBoth(_holdRequired());
}

const char* ShoulderController::stateName(State state) {
    switch (state) {
        case State::Disabled: return "Disabled";
        case State::StartUp: return "StartUp";
        case State::Stationary: return "Stationary";
        case State::Moving: return "Moving";
        case State::Passivated: return "Passivated";
        case State::Recovery: return "Recovery";
        case State::HardFailed: return "HardFailed";
    }
    return "Unknown";
}

const char* ShoulderController::faultName(Fault fault) {
    switch (fault) {
        case Fault::None: return "None";
        case Fault::SensorInvalid: return "Sensor invalid";
        case Fault::SensorHardFail: return "No recoverable sensor";
        case Fault::SourceChanged: return "Sensor source changed";
        case Fault::Position: return "Position outside limits";
        case Fault::Unsynchronized: return "Shoulders unsynchronized";
        case Fault::LegStuck: return "Leg stuck";
        case Fault::CommandStopped: return "Command stopped";
        case Fault::RecoveryLimit: return "Recovery limit exceeded";
    }
    return "Unknown";
}
