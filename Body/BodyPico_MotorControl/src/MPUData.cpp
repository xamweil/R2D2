#include "MPUData.h"

void MPUData::setData(int16_t accel_x, int16_t accel_y, int16_t accel_z, uint64_t t) {
    const uint32_t timestamp = static_cast<uint32_t>(t);
    if (timestamp == 0) {
        data.t = 0;  // Missing/stale data as defined by the serial protocol.
        return;
    }

    // A forwarded copy of an old sample must not refresh its age.
    if (timestamp == _lastSourceTimestamp) return;
    // Reject out-of-order samples, allowing uint32 timestamp wraparound.
    if (_lastSourceTimestamp != 0 &&
        timestamp - _lastSourceTimestamp >= 0x80000000UL) return;

    data.accel_x = accel_x;
    data.accel_y = accel_y;
    data.accel_z = accel_z;
    data.t = timestamp;
    _lastSourceTimestamp = timestamp;
    _lastUpdate = static_cast<uint32_t>(millis());
}

uint64_t MPUData::getAge() const {
    if (data.t == 0) return UINT64_MAX;
    return static_cast<uint32_t>(static_cast<uint32_t>(millis()) - _lastUpdate);
}
