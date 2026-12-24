# ESP32 camera gimbal

The ESP32 levels a two-axis camera cradle using an MPU6050 on the inner frame. It reads the IMU at about 200 Hz, estimates tilt with a gyro and accelerometer filter, and updates both STS position targets at about 50 Hz. Servo ID `2` drives the outer `roll_joint` and rotates the base of servo ID `1`. ID `1` drives the inner `pitch_joint` and moves the camera and IMU cradle. USB provides a console and CSV telemetry. A local button lets the controller run without a host after flashing.

## Wire and configure

| Connection | Generic ESP32 Dev Module profile |
|---|---|
| MPU6050 SDA / SCL | GPIO 21 / GPIO 22, I²C address `0x68` with AD0 low or `0x69` with AD0 high |
| STS interface RX / TX from the ESP32's perspective | GPIO 16 (RX) / GPIO 17 (TX), UART1, 1 Mbaud |
| Optional momentary button | GPIO 27 to ground, internal pull-up enabled |

Mount the IMU rigidly to the camera cradle. Use a 3.3 V-compatible I²C breakout and a half-duplex STS interface with compatible MCU-side logic levels and automatic direction control. Power the servos from a supply rated for your servos and connect the grounds. Verify the pin assignments for your ESP32 board before wiring. The table is the generic Dev Module profile. [MPU6050 electrical specification](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6000-datasheet1.pdf) · [ESP32 STS driver example](https://docs.waveshare.com/ST3215_Servo/Arduino-Use)

1. Stop `ros2_control` before connecting the ESP32 to the TTL bus. Verify that the outer and inner servos have distinct IDs and are in position mode (Mode 0). Keep one controller connected to the servo bus during operation.
2. Set the bus IDs, neutral encoder counts, encoder directions, and **measured lower and upper joint limits** in [board_config.hpp](include/board_config.hpp). `encoderDirection = -1` uses the ROS sign convention where an increase in raw count decreases the joint angle. Use the values that match physical motion and include cable clearance when measuring travel. Both axes are configured for ±60° (about ±1.047 rad) from joint zero, with a 0.25 rad/s speed cap. Set `travelVerified` to `true` after checking the bounds on the assembled gimbal.
3. Set `imuToCamera` to express camera-frame X, Y, and Z as signed sensor axes. `{{1, 2, 3}}` means aligned axes. `{{2, -1, 3}}` maps camera X to sensor Y and camera Y to negative sensor X. Keep a right-handed transform and verify the roll and pitch signs by tilting the cradle by hand. The target pose is the camera orientation recorded during calibration.

The build checks the firmware angle and speed limits against the nominal URDF. The firmware writes angle and speed targets and torque commands. Use the existing tools to set the servo ID, operating mode, and EEPROM angle limits. Keep the servo's stored angle range compatible with the measured firmware bounds.

## Stabilization output

The leveling loop outputs a **roll and pitch position in radians**. In STS Mode 0, the position target determines the direction of each move. The ESP32 reads each servo's signed encoder velocity and runs its own velocity PID to adjust the unsigned speed limit sent with that position. The PID uses a speed reference proportional to the remaining position error, a filtered derivative of measured speed, and an integral limited by available speed. Hold and reversal reset the speed controller. At hold, the firmware sends a nonzero raw speed value because STS interprets zero as the default maximum speed.

The per-axis `velocityPid` values in [board_config.hpp](include/board_config.hpp) are initial bench gains. Use `stream on` to compare `*_speed_rad_s` (measured), `*_ref_rad_s` (signed reference), and `*_cap_rad_s` (speed limit sent to the servo). Tune them with the camera installed and balanced. MoveIt is for planned moves when ROS owns the bus. Live leveling uses the local ESP32 loop.

## Build and run

From the workspace root, with PlatformIO installed:

```bash
cd src/sts_hardware_interface/firmware/esp32_gimbal
pio run
pio device list
```

Select the ESP32 programming port from that list. Use its device path for upload and monitoring. This example uses `/dev/ttyUSB0`.

```bash
esp32_port=/dev/ttyUSB0
pio run -t upload --upload-port "$esp32_port"
pio device monitor --port "$esp32_port" --echo
```

At boot, the firmware tries to disable torque on both servos. With the level camera supported and still, send `calibrate` over the serial monitor and wait for `calibration complete`. Send `arm` to enable stabilization. With the local button, hold for at least one second and release to calibrate, then tap to arm. A press while armed disarms the gimbal. USB power and data can be managed independently of the local control loop.

The console also accepts `disarm`, `status`, `stream on`, `stream off`, and `help`. `stream on` emits a CSV header and a row about every 100 ms with relative camera tilt, encoder angles, target angles, read-miss counts, and the longest target update interval since arming. Angles are in radians. The USB telemetry can feed a separate ROS bridge if needed.

An IMU sample older than 50 ms or servo feedback older than 100 ms triggers a latched fault. The firmware stops sending new targets and attempts to verify torque disable separately for each ID. If it reports `torque off unconfirmed`, secure the camera before handling the rig. Reconnection leaves the firmware disarmed until you explicitly arm again. After `imu_stale`, run `calibrate` again with the camera level and still.

## Bench checks

1. **Verify each axis.** Scan and label both servo IDs. With the ESP32 disconnected from the TTL bus, use the existing ROS or servo setup tool to command a small change on one axis at a time. Confirm the axis and encoder sign, then hand the bus back to the ESP32. With the firmware disarmed, tilt the camera by hand and check the IMU signs via `stream on`.
2. **Measure stabilization.** Support the balanced cradle and start at the configured low speed. Compare tilt with stabilization disabled and enabled while slowly moving the base in roll, pitch, and both directions together. Look for a correction in the opposite direction of the disturbance, then log residual tilt, settling time, and oscillation before increasing gains or speed.
3. **Verify fault behavior.** On a supported bench setup, simulate an IMU dropout and loss of either servo response. Confirm that each appears in telemetry, target streaming to the bus stops, and recovery requires an explicit arm. Software can verify torque off only for servos that reply.

Run the controller tests without a board from this firmware directory:

```bash
generated=$(mktemp -d)
description=../../../urdf_moveit/gimbal_v4_description
python3 "$description/scripts/joint_limits.py" \
  "$description/urdf/gimbal_nominal_servo.urdf" "$generated/gimbal_limits.hpp" --cpp
g++ -std=c++11 -Wall -Wextra -Werror -pedantic -I include -I "$generated" \
  src/gimbal.cpp test/controller_test.cpp -o /tmp/sts_gimbal_controller_test
/tmp/sts_gimbal_controller_test
```

# PlatformIO.ini for upload codes
```ini
[platformio]
default_envs = esp32dev

[env]
platform = espressif32@6.13.0
board = esp32dev
framework = arduino
monitor_speed = 115200

[env:esp32dev]
extra_scripts = pre:build_protocol.py
build_src_filter =
    +<*>
    -<i2c_scanner.cpp>
    -<mpu_test.cpp>

[env:i2c_scanner]
build_src_filter =
    -<*>
    +<i2c_scanner.cpp>
```

Expect : 
 IMU I2C frequency: 100000 Hz
 IMU WHO_AM_I: 0x75
 WARNING: Non-standard IMU identity
 IMU compatibility mode enabled

 IMU register 0x6B = 0x01 [PASS]
 IMU register 0x1A = 0x04 [PASS]
 IMU register 0x19 = 0x04 [PASS]
 IMU register 0x1B = 0x08 [PASS]
 IMU register 0x1C = 0x08 [PASS]
 IMU register 0x38 = 0x01 [PASS]

 IMU initialization successful

# Testing Procedure

### Stage 1: Compile Without Accessing Hardware

```bash
pio run -e esp32dev
```

### Stage 2: Upload With Your Consent and Motors Disabled

```bash
pio run -e esp32dev -t upload \
    --upload-port /dev/ttyUSB0
```

### Stage 3: Monitor Serial Output

```bash
pio device monitor \
    --port /dev/ttyUSB0 \
    --baud 115200
```