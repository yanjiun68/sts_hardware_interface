# V4 STS gimbal leveling simulation

This model closes the loop from the inner-cradle MPU6050 through a gravity estimate, roll and pitch position commands, and a per-axis velocity PID. The output joint angles are the compensation positions to send in STS Mode 0. The outer `roll_joint` drives servo ID `2`. The inner `pitch_joint` moves the camera and IMU cradle through servo ID `1`.

```mermaid
flowchart LR
    imu[MPU6050] --> filter[Gravity estimate]
    filter --> level[Leveling position controller]
    level -->|Roll and pitch angle targets| sts[STS position plant]
    level -->|Position targets| pid[Roll and pitch velocity PID blocks]
    sts -->|Encoder angle and speed| pid
    sts -->|Encoder angle| level
    pid -->|Per-axis speed limits| sts
    sts -->|Camera motion| imu
```

## Build and run

The [build script](build_sts_gimbal_stabilizer.m) contains the diagram layout, controller and sensor equations, and optional demo checks. It reads the joint limits from the V4 URDF. In MATLAB with Simulink installed, open this folder as the Current Folder and run:

```matlab
[model, modelFile, runDemo] = build_sts_gimbal_stabilizer();
open_system(model)
[simOut, summary] = runDemo(model);
```

In the ROS workspace, the builder finds the URDF in `gimbal_v4_description`. For MATLAB Drive, keep `urdf/gimbal_nominal_servo.urdf` beside the build script using this layout:

```text
STS_Gimbal_MATLAB/
├── build_sts_gimbal_stabilizer.m
└── urdf/
    └── gimbal_nominal_servo.urdf
```

Upload the ZIP, extract it in MATLAB Drive, and open the extracted `STS_Gimbal_MATLAB` folder before running the build. The builder reads the two joint limits from the XML, so the STL meshes and ROS packages are unnecessary for this simulation.

The builder creates `STSGimbalStabilizer.slx` in this folder. If you already have a saved model, close it after saving your changes and pass a fresh output directory. For example, use `[model, modelFile, runDemo] = build_sts_gimbal_stabilizer(tempname)`. The `runDemo` handle is optional and runs the nonlinear disturbance checks on the model you pass to it.

## Outputs and tuning

| Output | Meaning |
|---|---|
| `roll_cmd_rad` | Final outer position command for ID `2` |
| `pitch_cmd_rad` | Final inner position command for ID `1` |
| `camera_tilt_rad`, `base_tilt_rad` | Simulated camera and applied base tilt, in `[roll, pitch]` order |
| `joint_feedback_rad`, `joint_velocity_rad_s` | Quantized angle and speed feedback from the servo model |
| `speed_limit_rad_s`, `speed_reference_rad_s` | Per-axis STS speed cap and signed PID reference |

The two scopes show base versus camera tilt and target versus servo feedback. `simOut.yout` holds the eight root outputs in the table order. You can also inspect `simOut.estimated_tilt_rad` for the complementary-filter output.

The IMU and servo plant run at 200 Hz. The leveling and velocity requests update at 50 Hz. Model workspace values include initial `rollPid` and `pitchPid` gains as `[Kp; Ki; Kd]`, `positionGain`, `rateDampingSec`, and the two servo response time constants. Defaults follow the firmware’s ±0.20 rad travel and 0.25 rad/s cap, reduced if the shared V4 URDF bounds require it.

## Open PID Tuner

1. In **Velocity PID and speed caps**, find **Roll velocity PID** (ID `2`) and **Pitch velocity PID** (ID `1`). Both are native 2DOF Discrete PID Controller blocks, initialized with derivative on measured velocity.
2. Set `velocityTuningMode` to `true` in the Model Workspace. This feeds the same blocks with speed steps and an unsaturated first-order velocity plant. Encoder quantization, deadband, and position stops can give the full gimbal loop a zero small-signal gain at rest. [MathWorks linearization guidance](https://www.mathworks.com/help/slcontrol/ug/plant-cannot-be-linearized-or-linearizes-to-zero.html)
3. Open one PID block and click **Tune**, then **Update Block** to apply the result. Repeat for the other axis. The Tune button requires Simulink Control Design. You can also edit the P, I, and D fields directly. [MathWorks PID Controller block](https://www.mathworks.com/help/simulink/slref/discretepidcontroller2dof.html)
4. Set `velocityTuningMode` back to `false` and run `[simOut, summary] = runDemo(model)`. Compare camera tilt and speed tracking on the nonlinear plant before saving the gains.

The native PID blocks use Simulink's clamping and reset behavior. Their state updates can differ from the ESP32 implementation. For a firmware starting point, use the tuned P, I, and D only after confirming that the derivative remains on measurement (`c = 0`) and the model's filter coefficient matches the firmware (`N = 12.5`). Validate any transferred gains on the assembled gimbal.

## Simulation checks

- The nonlinear run checks that both joint commands oppose their imposed base tilts, respect travel and speed caps, and return the camera within `0.02 rad` of level during the final second.
- In tuning mode, run `sim(model)` and check the **Velocity reference and feedback** scope. Both feedback signals should track the default `0.08 rad/s` tuning step.

The servo response and IMU are simulation models. The demo assumes a calibrated, level start and omits physical bus faults, backlash, and translational acceleration. Measure the real travel and actuator response before applying simulated gains to the hardware.
