#ifndef MPUDATA_H
#define MPUDATA_H

#include <Arduino.h>

struct IMUData {
    int16_t accel_x = 0;
    int16_t accel_y = 0;
    int16_t accel_z = 0;
    uint64_t t = 0;
};

class MPUData {
public:
    MPUData() = default;
    void setData(int16_t accel_x, int16_t accel_y, int16_t accel_z, uint64_t t);
    uint64_t getAge() const;
    uint32_t getLastUpdate() const { return _lastUpdate; }

    IMUData data;

private:
    uint32_t _lastUpdate = 0;
    uint32_t _lastSourceTimestamp = 0;
};

#endif
