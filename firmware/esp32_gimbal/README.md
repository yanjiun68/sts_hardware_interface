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
2. Set the bus IDs, neutral encoder counts, encoder directions, and **measured lower and upper joint limits** in [board_config.hpp](include/board_config.hpp). `encoderDirection = -1` uses the ROS sign convention where an increase in raw count decreases the joint angle. Use the values that match physical motion and include cable clearance when measuring travel. Both axes are configured for ±60° (about ±1.047 rad) from joint zero, with a 1.58 rad/s speed cap for faster response to sudden changes. Set `travelVerified` to `true` after checking the bounds on the assembled gimbal.
3. Set `imuToCamera` to express camera-frame X, Y, and Z as signed sensor axes. `{{1, 2, 3}}` means aligned axes. `{{2, -1, 3}}` maps camera X to sensor Y and camera Y to negative sensor X. Keep a right-handed transform and verify the roll and pitch signs by tilting the cradle by hand. The target pose is the camera orientation recorded during calibration.

The build checks the firmware angle and speed limits against the nominal URDF. The firmware writes angle and speed targets and torque commands. Use the existing tools to set the servo ID, operating mode, and EEPROM angle limits. Keep the servo's stored angle range compatible with the measured firmware bounds.

## Stabilization output

The leveling loop outputs a **roll and pitch position in radians**. In STS Mode 0, the position target determines the direction of each move. The ESP32 reads each servo's signed encoder velocity and runs its own velocity PID to adjust the unsigned speed limit sent with that position. The PID uses a speed reference proportional to the remaining position error, a filtered derivative of measured speed, and an integral limited by available speed. Hold and reversal reset the speed controller. At hold, the firmware sends a nonzero raw speed value because STS interprets zero as the default maximum speed.

The per-axis `velocityPid` values in [board_config.hpp](include/board_config.hpp) are initial bench gains. Use `stream on` to compare `*_speed_rad_s` (measured), `*_ref_rad_s` (signed reference), and `*_cap_rad_s` (speed limit sent to the servo). Tune them with the camera installed and balanced. MoveIt is for planned moves when ROS owns the bus. Live leveling uses the local ESP32 loop.

## Build and upload

From the workspace root, build all four environments without connecting to hardware.

```bash
cd src/sts_hardware_interface/firmware/esp32_gimbal
pio run -e esp32dev -e i2c_scanner -e servo_test -e imu_test
bash test/run_native.sh
```

| Environment | Purpose |
|---|---|
| `esp32dev` | Production controller and diagnostic console. Default for `pio run`. |
| `i2c_scanner` | Address discovery and register probes. |
| `servo_test` | Read-only STS discovery and repeated read tests. |
| `imu_test` | IMU configuration readback and raw and scaled sensor data. |

Select the ESP32 USB serial port with `pio device list`. Close the serial monitor before uploading. Substitute the appropriate environment below. Uploading any diagnostic environment replaces the firmware currently on the board. Restore `esp32dev` before commissioning stabilization.

```bash
port=/dev/ttyUSB0
pio run -e servo_test -t upload --upload-port "$port"
pio device monitor --port "$port" --baud 115200 --echo
```

## Commission the bus and the encoder mapping

1. Support the cradle and keep a single host on the TTL bus. In `servo_test`, send `scan` to discover all responding unicast IDs, then `test` to run 1,000 motion register reads per configured servo. Use `test 100` for a shorter run or `test 10000` for a longer one. The test prints ping status, mode, torque register, encoder, signed velocity, voltage and temperature register values, stored angle limits, response errors, and maximum transaction time. `-1` in register fields indicates unavailable data. A signed velocity is valid only alongside a valid encoder reading. The diagnostic firmware sends no torque or motion commands.
2. Check that outer and inner report the intended IDs and Mode 0. Confirm that each raw encoder position is within 0–4095. Use the existing ROS or servo setup tool with the ESP32 disconnected when you need to configure an ID or mode, inspect EEPROM, or command a small supervised movement. Capture the center counts at mechanical joint zero, verify the sign for each axis, and measure both usable endpoints with clearance for the cables. Convert displacement from center using `direction * (ticks - center) * 2π / 4096`. Check the bounds against the servo's stored limits and the generated URDF travel before setting `travelVerified` in the board config. Record the measured values separately.
3. Restore production firmware. Use `diag encoder` to compare raw values, converted angles, configured limits, and feedback age. Torque confirmation is based on a valid readback of the requested state. When there is no reliable readback, support the mechanism and isolate servo power before handling it. Software cannot guarantee physical torque removal when communication is unavailable.

## Commission the IMU

1. Upload `i2c_scanner` and check that the expected address responds. `WHO_AM_I` is register `0x75`. A standard MPU6050 returns `0x68` at either supported I²C address. A device that returns register addresses as data has yet to demonstrate usable register reads.
2. With servo power isolated, upload `imu_test`. Check that identity remains stable across power cycles and configuration writes read back correctly. The diagnostic prints the failed register and expected and observed values on failure. A healthy sensor prints raw axes, acceleration in g, angular velocity in rad/s, their magnitudes, sample frequency, interval statistics, I²C error counts, and per-axis standard deviation over each reporting window.
3. Hold the IMU still and record several windows. Acceleration magnitude should be near 1 g and gyro magnitude near zero. For reference, production calibration requires 200 consecutive accepted samples, acceleration magnitude 0.90–1.10 g, and gyro magnitude at most 0.08 rad/s. Motion, drift in orientation during collection, and sample gaps can restart the window.
4. Place each of the six sensor faces upward in turn. Confirm the corresponding acceleration axis changes to roughly +1 g or −1 g with both perpendicular axes near zero. Rotate through a known angle around each sensor axis. Send `zero` before each rotation, then compare `integrated_gyro_deg` with the known angle. This diagnostic integrates fresh rates between reports. Keep the trial short to limit gyro bias drift, and repeat in both directions. Confirm the mapped camera axes from `imuToCamera` with the sensor on the cradle.
5. Check that healthy sampling is near the configured 200 Hz and inspect interval and error counters under expected wiring and power conditions. A repeated `not_ready` count is expected because polling is faster than the sensor clock. A rising `i2c_error` count indicates a transfer problem. All-zero six-axis frames are counted as invalid and do not refresh feedback. Repeat these checks when both servo power and the serial bus are present, with motion disabled.
6. A standard identity can continue through the normal ARM checks. An alternative identity can initialize only if enabled in the board config and can arm only once `imuCompatibilityValidated` is explicitly set based on physical validation. Register readback establishes register behavior only. Verify scaling, signs, timing, stationary noise, and repeatability using the checks above before declaring compatibility. Unknown or unsupported identities block arming.

## Production console

At startup the controller pings both IDs and requests torque OFF independently. Startup and recovery never enable torque. After any fault, inspect the diagnostic output and explicitly recover before arming.

| Command | Result |
|---|---|
| `help`, `version` | Show commands or build revision and timestamp. The revision identifies HEAD, which may have local changes. |
| `status`, `stream on`, `stream off` | Print one legacy CSV row or toggle the 10 Hz stream. Streaming starts disabled. |
| `diag all`, `diag bus`, `diag servo <ID>` | Snapshot of bus config and per-servo results, device status, feedback age, read timings, and torque requests. |
| `diag imu`, `diag encoder` | Sensor identity and read counters, or raw and converted joint measurements, software bounds, and cached internal angle register bounds when readable. |
| `diag calibration`, `diag timing` | Calibration counts and last rejection, or last and maximum loop, polling, target, console, telemetry, and arming timings in microseconds. |
| `diag arm` | Read-only snapshot reporting observable prerequisites for both axes. Torque-disable and staged target verification happen when requested by the relevant hardware operation. |
| `diag fault` | Current fault, primary and secondary fault history, initiating stage and timestamps, and current per-servo communication and torque confidence. |
| `scan` | Read-only unicast scan while idle. Disarm cancels it. |
| `recover` | Stop motion updates, confirm both torque registers OFF, and verify fresh encoders, travel and position mode. Resolve stale IMU feedback if it caused a fault. Returns to disarmed on success. |
| `calibrate`, `arm`, `disarm` | Capture a stationary reference, start staged arming, or cancel arming and request torque OFF on both servos. |

Send commands followed by a newline:

1. Send `stream off`, `diag all`, then `diag arm`. If faulted, fix the reported conditions and send `recover`. A recoverable controller can remain uncalibrated. If the IMU was unavailable, use `calibrate` after fixing it to reinitialize the device before retrying recovery.
2. Support the level cradle. Send `calibrate` and wait for `calibration complete`. Check `diag calibration` if progress stalls.
3. Send `diag arm` again. Check travel verification, detected identity and compatibility, fresh IMU and encoder feedback, Mode 0 on both servos, both torque states confirmed OFF, and no active fault.
4. Send `arm`, hold the cradle still through the staged checks, and wait for `# armed`. The controller verifies both initial position command blocks and checks whether either encoder has moved from its staged ticks. It verifies torque enable on both servos before sending stabilization targets. Any failed stage attempts both torque-disable operations.
5. Send `stream on` to monitor the loop. Send `disarm` at any time. If using the local button, hold for at least one second and release to calibrate, then tap to arm. A press while armed or arming requests disarm.

The legacy CSV columns retain their ordering and meanings. `imu_misses` still counts polls without usable samples. It can rise during normal operation with faster data-ready polling. Use `diag imu` for the separate counts. Diagnostic snapshots are tagged with `#` and can be used without starting CSV streaming. The firmware queues console output and drops CSV rows when the USB buffer is busy. `diag timing` reports drops.

## Timing and troubleshooting

The MPU6050 is configured for 200 Hz and polled for data-ready at about 2.5 ms intervals to reduce sampling phase drift. Encoder reads alternate in 10 ms slots, giving each axis a nominal 20 ms feedback interval. Target updates are nominally 20 ms and USB CSV rows 100 ms. Servo receive waits retain their 3 ms deadline per response. Arming and rollback perform one stage per loop, with at most three STS transactions in an enable stage. Existing 50 ms IMU and 100 ms encoder age limits still apply. `diag timing`, `diag bus`, and `diag imu` show actual timings. Worst-case hardware timing and UART turnaround have to be measured on the assembled rig.

| Fault | Meaning and check |
|---|---|
| `torque_off_unconfirmed` | Use `diag bus` to identify the servo and the write and readback results. A missing write ACK can coexist with a valid torque OFF readback. A missing, invalid or mismatched readback cannot confirm OFF. |
| `arming_failed` | Use `diag fault` for the failed stage. Check mode, commanded register readback, encoder movement during staging, and torque-enable readback. Inspect the initiating fault as well as any rollback failure. |
| `imu_stale` | Check ID, readiness, I²C errors and sample age in `diag imu`. Fix communication, recalibrate, and recover. |
| `outer_stale` / `inner_stale` | Inspect the corresponding servo's status, recent communication results, and latency. Verify its ID, power, and cabling. |
| `outer_outside_travel` / `inner_outside_travel` | Support the cradle and examine raw encoder, center, direction, and software limits with `diag encoder`. Restore a verified position before recovery. |
| `calibration_timeout` | Check gravity and motion rejects, consecutive sample count, timing resets, and IMU error counters. Retry with the cradle stationary after fixing the cause. |

For a bus timeout affecting both IDs, check servo supply under load, common ground, crossed UART RX/TX on the adapter side, half-duplex direction, 1 Mbaud on both ends, and that no other host is connected. If electrically accessible, capture UART TX, RX, and bus data around the transmit-to-receive turnaround. Corrupt frames or a returned copy of the instruction can show up as header, ID, length, or checksum errors. These results identify what the parser observed; they cannot prove which electrical fault produced it. The driver retains transmit-only flush and the existing receive deadline; no hardware evidence justified changing turnaround or discarding suspected echo bytes.

## Hardware acceptance (pending)

All items below require physical hardware. Native tests simulate UART and I²C responses and exercise normal operation and faults without enabling a motor.

| Item | Bench acceptance |
|---|---|
| Cold startup, servo discovery and reliability | Both configured IDs respond. Each passes 1,000 consecutive reads. Both report Mode 0, valid encoders, and valid torque OFF readback or the firmware explicitly faults. |
| Mechanical and IMU commissioning | Verify travel, cable clearance, encoder directions, stable IMU identity, six-face accelerometer readings, gyro angle response, sample age, and calibration within the existing timeout. |
| Arm and stabilization | All applicable ARM checks pass. Perform 20 supervised ARM/DISARM cycles. Verify both axes counter small base movements, compare tilt with/without stabilization, and record oscillation and residual tilt. |
| Feedback loss and partial arming | On a supported rig, exercise loss of either servo and the IMU separately. Confirm target updates stop, both rollback legs are attempted, and the console show the initiating fault and any unknown torque state. |
| Recovery and console | Confirm recovery never enables torque, explicit ARM is required, and commands remain responsive while streaming. Check actual latency and UART turnaround where needed. |

### Set IMU steady point

fault,torque_off_unconfirmed,0,1,0.0633,0.0130,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,6,23723,23723,0

fault,torque_off_unconfirmed,0,1,0.0631,0.0129,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,6,23728,23727,0
