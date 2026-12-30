#include "SensorVoting.h"
#include <math.h>

SensorVoting::SensorVoting(const Inputs& inputs) : SensorVoting(inputs, Config{}) {}

SensorVoting::SensorVoting(const Inputs& i, const Config& c)
    : _body(i.body), _maxMpuSkewMs(c.maxMpuSkewMs),
      _signals{
          {&i.shoulderPotLeft,  nullptr, c.shoulderLeftAnalog},
          {nullptr, &i.shoulderLeft,  c.shoulderLeftMpu.limits,  c.shoulderLeftMpu.offsetDeg,  c.shoulderLeftMpu.invert},
          {&i.shoulderPotRight, nullptr, c.shoulderRightAnalog},
          {nullptr, &i.shoulderRight, c.shoulderRightMpu.limits, c.shoulderRightMpu.offsetDeg, c.shoulderRightMpu.invert},
          {nullptr, &i.footLeft, c.footLeftMpu.limits, c.footLeftMpu.offsetDeg, c.footLeftMpu.invert},
          {nullptr, &i.footRight, c.footRightMpu.limits, c.footRightMpu.offsetDeg, c.footRightMpu.invert},
          {nullptr, &i.head, c.headMpu.limits, c.headMpu.offsetDeg, c.headMpu.invert}
      },
      _channels{
          {{&_signals[LEFT_ANALOG], &_signals[LEFT_MPU]}}, // ShoulderLeft: analog first
          {{&_signals[RIGHT_ANALOG], &_signals[RIGHT_MPU]}}, // ShoulderRight: analog first
          {{&_signals[FOOT_LEFT_MPU], nullptr}},     // FootLeft
          {{&_signals[FOOT_RIGHT_MPU], nullptr}},     // FootRight
          {{&_signals[HEAD_MPU], nullptr}}      // Head
      } {
    for (auto& s : _signals) {
        if (!_checkConfig(s)) s.status = {State::HardFailed, Fault::Configuration, 0};
    }
}

void SensorVoting::setup() {
    analogReadResolution(ADC_RESOLUTION_BITS);
    for (auto& s : _signals) {
        if (s.analog) s.analog->setup();
    }
}

void SensorVoting::update() {
    // Both analog sensors are read exactly once per cycle.
    for (auto& s : _signals) {
        if (s.analog) s.analog->update();
    }
    const uint32_t now = static_cast<uint32_t>(millis());

    // Validate every source independently, even an unused fallback.
    for (auto& s : _signals) {
        if (s.status.state == State::HardFailed) continue;
        if (s.analog) _readAnalog(s, now);
        else _readMpu(s, now);
        _checkSignal(s, now);
    }

    for (auto& channel : _channels) {
        channel.selected = nullptr;
        for (auto* s : channel.sources) {
            if (s && s->status.state == State::Valid) {
                channel.selected = s;
                break;
            }
        }
    }
}

const SensorVoting::Signal* SensorVoting::_selected(Angle angle) const {
    const size_t index = static_cast<size_t>(angle);
    if (index >= ANGLE_COUNT) return nullptr;
    const Signal* s = _channels[index].selected;
    return s && s->status.state == State::Valid ? s : nullptr;
}

float SensorVoting::getAngle(Angle angle) const {
    const auto* s = _selected(angle);
    return s ? s->previousAngle : NAN;
}

bool SensorVoting::isValid(Angle angle) const {
    return _selected(angle) != nullptr;
}

SensorVoting::Source SensorVoting::_source(const Signal& s) {
    return s.analog ? Source::Analog : Source::MPU;
}

SensorVoting::Source SensorVoting::getSelectedSource(Angle angle) const {
    const auto* s = _selected(angle);
    return s ? _source(*s) : Source::None;
}

SensorVoting::Status SensorVoting::getStatus(Angle angle, Source source) const {
    const size_t index = static_cast<size_t>(angle);
    if (index < ANGLE_COUNT) {
        for (const auto* s : _channels[index].sources) {
            if (s && _source(*s) == source) return s->status;
        }
    }
    return {};
}

void SensorVoting::_setData(Signal& s, float angle, uint32_t sampleMs) {
    s.angle = angle;
    s.sampleMs = sampleMs;
    s.available = true;
    s.newSample = true;
}

void SensorVoting::_invalidate(Signal& s, Fault fault) {
    s.available = false;
    s.newSample = false;
    s.inputFault = fault;
}

void SensorVoting::_readAnalog(Signal& s, uint32_t now) {
    // Travel and calibration must leave the ADC rails outside the valid range.
    const uint16_t raw = s.analog->getRawValue();
    if (s.analog->isValid() && raw > 0 && raw < ADC_RAW_MAX) {
        _setData(s, s.analog->getAngle(), now); // Already body-relative.
    } else {
        _invalidate(s, Fault::NoData);
    }
}

void SensorVoting::_readMpu(Signal& s, uint32_t now) {
    const uint32_t bodyTs = static_cast<uint32_t>(_body.data.t);
    const uint32_t mpuTs = static_cast<uint32_t>(s.mpu->data.t);
    if (!bodyTs || !mpuTs) { _invalidate(s, Fault::NoData); return; }

    const uint32_t bodyAge = now - _body.getLastUpdate();
    const uint32_t mpuAge = now - s.mpu->getLastUpdate();
    const uint32_t age = bodyAge > mpuAge ? bodyAge : mpuAge;
    if (age >= s.limits.maxAgeMs) { _invalidate(s, Fault::Timeout); return; }

    if (bodyTs == s.lastBodyTs || mpuTs == s.lastMpuTs) return;
    s.lastBodyTs = bodyTs;
    s.lastMpuTs = mpuTs;

    const float bx = _body.data.accel_x, by = _body.data.accel_y, bz = _body.data.accel_z;
    const float mx = s.mpu->data.accel_x, my = s.mpu->data.accel_y, mz = s.mpu->data.accel_z;
    const float bYZ = by * by + bz * bz, mYZ = my * my + mz * mz;
    // Relative signed YZ tilt requires a usable gravity projection in both frames.
    if (bYZ <= 0.0f || mYZ <= 0.0f ||
        bYZ < MPU_MIN_YZ_PROJECTION_SQ * (bYZ + bx * bx) || mYZ < MPU_MIN_YZ_PROJECTION_SQ * (mYZ + mx * mx)) {
        _invalidate(s, Fault::MpuGeometry);
        return;
    }

    // Existing ShoulderMotor sign convention, also used provisionally for feet/head.
    float angle = -atan2f(by * mz - bz * my, by * my + bz * mz) * RAD_TO_DEG;
    angle = (s.invert ? -angle : angle) + s.offsetDeg;
    // Keep angles signed after mounting calibration.
    angle = remainderf(angle, DEGREES_PER_REVOLUTION);
    _setData(s, angle, now - age); // The older dependency determines pair freshness.
}

bool SensorVoting::_checkConfig(const Signal& s) const {
    const auto& l = s.limits;
    return (s.analog != nullptr) != (s.mpu != nullptr) &&
           isfinite(l.minAngle) && isfinite(l.maxAngle) && l.minAngle < l.maxAngle &&
           isfinite(l.maxRate) && l.maxRate > 0.0f &&
           isfinite(l.changeAllowance) && l.changeAllowance >= 0.0f &&
           l.maxAgeMs > 0 && l.recoveryMs > 0 && l.maxFailures > 0 &&
           isfinite(s.offsetDeg);
}

bool SensorVoting::_checkTiming(const Signal& s, uint32_t now) const {
    return now - s.sampleMs < s.limits.maxAgeMs;
}

bool SensorVoting::_checkPosition(const Signal& s) const {
    return isfinite(s.angle) && s.angle >= s.limits.minAngle && s.angle <= s.limits.maxAngle;
}

bool SensorVoting::_checkChange(const Signal& s) const {
    if (!s.hasPrevious) return true;
    const float dt = (s.sampleMs - s.previousMs) * MS_TO_SECONDS;
    const float allowed = s.limits.changeAllowance + s.limits.maxRate * dt;
    return fabsf(s.angle - s.previousAngle) <= allowed;
}

void SensorVoting::_fail(Signal& s, Fault fault) {
    if (s.status.state == State::Valid) ++s.status.failCount;
    s.status.state = s.status.failCount >= s.limits.maxFailures ? State::HardFailed : State::Invalid;
    s.status.fault = fault;
    s.hasPrevious = false;
    s.newSample = false;
}

void SensorVoting::_checkSignal(Signal& s, uint32_t now) {
    if (!s.available) { _fail(s, s.inputFault); return; }
    if (!_checkTiming(s, now)) { _fail(s, Fault::Timeout); return; }
    if (!s.newSample) return;
    s.newSample = false;

    // A long gap cannot preserve qualification even if update() was not called.
    if (s.hasPrevious && s.sampleMs - s.previousMs >= s.limits.maxAgeMs) {
        _fail(s, Fault::Timeout);
        if (s.status.state == State::HardFailed) return;
    }
    if (!_checkPosition(s)) { _fail(s, Fault::Position); return; }
    if (!_checkChange(s)) { _fail(s, Fault::Change); return; }

    s.previousAngle = s.angle;
    s.previousMs = s.sampleMs;
    s.hasPrevious = true;
    s.status.fault = Fault::None;

    if (s.status.state == State::Invalid) {

        s.status.state = State::Recovering;
        s.recoveryStartMs = s.sampleMs;

    } else if (s.status.state == State::Recovering &&
            s.sampleMs - s.recoveryStartMs >= s.limits.recoveryMs) {

        s.status.state = State::Valid;
        s.lastDecayMs = s.sampleMs;

    } else if (s.status.state == State::Valid &&
            s.status.failCount > 0 &&
            s.sampleMs - s.lastDecayMs >= FAIL_COUNTER_DECAY_MS) {

        --s.status.failCount;
        s.lastDecayMs = s.sampleMs;
    }
}
