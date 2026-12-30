# motor_control

ROS2 node managing bidirectional serial communication with the
Raspberry Pi Pico (`/dev/ttyACM0`).

Responsibilities:
- Forward motor commands to the Pico.
- Collect and periodically forward IMU data.
- Receive and cache voted sensor angles and their validity flags.
- Receive Pico diagnostic messages and forward them to ROS2 logging.
- Automatically reconnect if the serial connection is lost.

## Subscribed topics

| Topic             | Type                      | Description              |
|------------------|---------------------------|--------------------------|
| `/motor_command` | `serial_msg/msg/MotorCommand` | Motor command messages |
| `/Head/mpu`      | `tcp_msg/msg/MPU6500Sample`   | Head IMU sample        |
| `/Body/mpu`      | `tcp_msg/msg/MPU6500Sample`   | Body IMU sample        |
| `/leg_l/imu/foot`| `tcp_msg/msg/MPU6500Sample`   | Left foot IMU sample   |
| `/leg_l/imu/leg` | `tcp_msg/msg/MPU6500Sample`   | Left leg IMU sample    |
| `/leg_r/imu/foot`| `tcp_msg/msg/MPU6500Sample`   | Right foot IMU sample  |
| `/leg_r/imu/leg` | `tcp_msg/msg/MPU6500Sample`   | Right leg IMU sample   |

## Message format

`MotorCommand` uses bounded dynamic arrays (up to 6 entries). Each index corresponds to one motor command — all arrays must be the same length.

| Field        | Type          | Description                        |
|--------------|---------------|------------------------------------|
| `ids`        | `uint8[<=6]`  | Motor indices to update            |
| `enable`     | `bool[<=6]`   | Enable motor                       |
| `direction`  | `bool[<=6]`   | Direction (`false`=forward)        |
| `angle_set`  | `bool[<=6]`   | Apply `angle` value                |
| `velocity_set` | `bool[<=6]` | Apply `velocity` value             |
| `angle`      | `float32[<=6]`| Target angle in degrees            |
| `velocity`   | `uint8[<=6]`  | Target velocity (0–100)            |

### Motor indices

| Index | Name         |
|-------|--------------|
| 0     | mid_foot     |
| 1     | head         |
| 2     | left_shoulder|
| 3     | right_shoulder|

## Running

```bash
ros2 launch motor_control launch.py
```
The node sends motor commands on change and forwards cached IMU
data periodically to the Pico.

The serial connection operates bidirectionally at 115200 baud.
A separate receiver thread processes incoming Pico frames.

If the connection is lost, the node attempts to reconnect every 3 s.

The serial port must not be opened by a separate serial monitor
while the node is running.

## Sending commands

Set a single motor via CLI:
```bash
ros2 topic pub --once /motor_command serial_msg/msg/MotorCommand \
  "{ids: [1], enable: [true], direction: [false], angle_set: [true], velocity_set: [false], angle: [45.0], velocity: [0]}"
```

Set multiple motors in one message:
```bash
ros2 topic pub --once /motor_command serial_msg/msg/MotorCommand \
  "{ids: [1, 2], enable: [true, true], direction: [false, true], angle_set: [true, false], velocity_set: [false, true], angle: [45.0, 0.0], velocity: [0, 128]}"
```


## Wire protocol

Four frame types are exchanged over serial:

| Direction | Frame | SOF | Frequency |
|-----------|-------|-----|-----------|
| Jetson → Pico | Motor commands | `0xAA` | On change, max. 20 Hz |
| Jetson → Pico | IMU data | `0xAB` | 40 Hz |
| Pico → Jetson | Voted angles | `0xAC 0x5A` | 50 Hz |
| Pico → Jetson | Diagnostic logs | `0xAC 0x5A` | Event-driven |

All multi-byte values are encoded in little-endian byte order.

### 1) Motor command frame

Sent immediately on command updates, with a minimum spacing of 50 ms.
```
byte 0: 0xAA (start-of-frame)
bytes 1–4: control word (u32 LE) — 4 bits per motor: enable | direction | angle_set | velocity_set
bytes 5–34: 5 bytes per motor × 6 motors — float32 LE angle + uint8 velocity
```

### 2) IMU frame

Sent periodically at ~40 Hz.

Order of IMUs:
1. head
2. body
3. left foot
4. left leg
5. right foot
6. right leg

Each IMU contributes:

- `accel_x` (`int16`)
- `accel_y` (`int16`)
- `accel_z` (`int16`)
- `ts_ms` (`uint32`)

```
byte 0: 0xAB (start-of-frame)
bytes 1–60: 6 IMUs × 10 bytes each
```

### Pico → Jetson return protocol

The return protocol is defined in `pico_protocol.h`,
which must be identical on the Jetson and Pico.

All return frames use the following structure:

```
bytes 0–1: SOF (0xAC 0x5A)
byte 2:    Frame type (uint8)
byte 3:    Payload length (uint8)
bytes 4–n: Payload (max. 128 bytes)
last 2:    CRC16 (uint16 LE)
```

CRC-16/CCITT-FALSE:
- Polynomial: `0x1021`
- Initial value: `0xFFFF`
- Covers frame type, payload length and payload.

Invalid frames are discarded and the receiver automatically
attempts to resynchronize.

### 3) Voted angles frame

Frame type: `0x01`

Sent periodically at 50 Hz.

| Payload field | Type | Size |
|---------------|------|------|
| Sequence counter | uint16 | 2 bytes |
| Validity bitmask | uint8 | 1 byte |
| Angles | float32[5] | 20 bytes |

Total frame size: 29 bytes.

Angle order and corresponding validity bits:

| Index / Bit | Angle |
|-------------|-------|
| 0 | Left shoulder |
| 1 | Right shoulder |
| 2 | Left foot |
| 3 | Right foot |
| 4 | Head tilt |

All angles are expressed in degrees relative to the body.

Invalid angles are transmitted as zero. The validity bitmask,
not the angle value, determines whether a measurement is valid.

The sequence counter wraps around after 65535 and is used
for communication diagnostics, not as a timestamp.

### 4) Diagnostic log frame

Frame type: `0x02`

Sent on relevant events, such as sensor failures and hard failures.

| Payload field | Type |
|---------------|------|
| Severity | uint8 |
| Message | 1–127 text bytes |

Severity levels:

| Value | Level |
|-------|-------|
| 0 | DEBUG |
| 1 | INFO |
| 2 | WARN |
| 3 | ERROR |

Messages are forwarded to the corresponding ROS2 logging level.

Log messages are event-driven and are not part of the periodic
sensor transmission. Delivery is not acknowledged.

If an IMU is missing or stale, its forwarded `ts_ms` is set to `0`.

If an IMU is missing or no update has been received for more
than 100 ms, its forwarded `ts_ms` is set to `0`.

Devices do not require a synchronized clock.
Sensor freshness is evaluated using local reception times.

## Logging and diagnostics

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `log_voted_angles` | bool | false | Log voted angles at 1 Hz |

Enable periodic angle logging:

```bash
ros2 param set /motor_control log_voted_angles true
```

Disable periodic angle logging:

```bash
ros2 param set /motor_control log_voted_angles false
```

Disabling periodic logging does not disable telemetry reception
or event-driven diagnostic messages.

### Viewing logs

Enter the central communication container:

```bash
docker exec -it central_comm bash
```

Monitor the motor control log:

```bash
tail -F /home/ros/ros2_ws/log/motor_control.log
```

Search for hard failures:

```bash
grep -i "hard fail" /home/ros/ros2_ws/log/motor_control.log
```
