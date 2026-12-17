function [model, modelFile, runDemo] = build_sts_gimbal_stabilizer(outputFolder)
% Build a closed-loop Simulink model for the V4 MPU6050 and STS gimbal.
% Run the model to get roll_cmd_rad (ID 2) and pitch_cmd_rad (ID 1).
% The optional runDemo function handle runs and checks the default disturbance case.
source = fileparts(mfilename('fullpath'));
if nargin == 0
    outputFolder = source;
end
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
[ok, folder] = fileattrib(outputFolder);
assert(ok, 'Cannot resolve the output folder.');
model = 'STSGimbalStabilizer';
modelFile = fullfile(folder.Name, [model '.slx']);
assert(~bdIsLoaded(model), 'Close %s before building it.', model);
assert(~isfile(modelFile), 'Model already exists. Choose a different output folder to build a fresh copy.');

urdf = fullfile(source, 'urdf', 'gimbal_nominal_servo.urdf');
if ~isfile(urdf)
    urdf = fullfile(source, '..', '..', 'urdf_moveit', 'gimbal_v4_description', ...
                    'urdf', 'gimbal_nominal_servo.urdf');
end
assert(isfile(urdf), ...
    'Place gimbal_nominal_servo.urdf in an urdf folder next to build_sts_gimbal_stabilizer.m.');
[urdfLower, urdfUpper, urdfVelocity] = readJointLimits(urdf);

load_system('simulink');
new_system(model);
try
    set_param(model, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
        'FixedStep', 'imuTs', 'EnableMultiTasking', 'off', 'StopTime', '10', ...
        'ReturnWorkspaceOutputs', 'on', 'SaveOutput', 'on', ...
        'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
    ws = get_param(model, 'ModelWorkspace');
    params = struct( ...
        'imuTs', 0.005, 'controlTs', 0.020, 'encoderStep', 2*pi/4096, ...
        'jointLower', max(urdfLower, [-0.20; -0.20]), ...
        'jointUpper', min(urdfUpper, [0.20; 0.20]), ...
        'maxSpeedRadS', min([0.25; urdfVelocity]), ...
        'positionGain', 0.35, 'rateDampingSec', 0.06, ...
        'rollPid', [0.40; 0.50; 0.010], 'pitchPid', [0.40; 0.50; 0.010], ...
        'velocityTuningMode', false, 'tuningSpeedRadS', 0.08, 'velocityFilterN', 12.5, ...
        'servoPositionTau', 0.08, 'servoVelocityTau', 0.04, ...
        'baseAmplitudeRad', [0.12; -0.09], 'baseStartSec', [1; 3], 'baseRampSec', 0.40);
    names = fieldnames(params);
    for k = 1:numel(names)
        assignin(ws, names{k}, params.(names{k}));
    end

    % Sensors, tilt estimation, and encoder feedback at the 200 Hz base rate.
    block('Sources/Digital Clock', 'Time', [25 40 90 68], 'SampleTime', 'imuTs');
    constant('Base roll and pitch', 'baseAmplitudeRad', [25 91 135 121]);
    constant('Disturbance start', 'baseStartSec', [25 142 135 172]);
    constant('Disturbance ramp', 'baseRampSec', [25 191 135 221]);
    fn('base_disturbance', 'Base tilt', [185 44 335 223]);
    fn('camera_imu', 'Camera pose and MPU6050', [407 45 605 208]);
    delay('Previous camera pose', 'eye(3)', 'imuTs', [646 190 757 224]);
    constant('IMU period', 'imuTs', [400 259 492 287]);
    fn('estimate_gravity', 'Complementary filter', [680 48 871 153]);
    delay('Previous down vector', '[0; 0; -1]', 'imuTs', [827 252 955 285]);

    rate('Gravity at 50 Hz', 'controlTs', [904 49 1002 79]);
    rate('Gyro at 50 Hz', 'controlTs', [904 104 1002 134]);
    rate('Encoder position at 50 Hz', 'controlTs', [903 321 1023 355]);
    rate('Encoder velocity at 50 Hz', 'controlTs', [903 396 1023 430]);

    % Two nested control loops at 50 Hz. Delays hold the previous controller state.
    constant('Leveling parameters', ...
        '[controlTs; positionGain; rateDampingSec; maxSpeedRadS; jointLower; jointUpper]', ...
        [1035 28 1211 58]);
    fn('level_targets', 'Leveling position targets', [1262 75 1453 247]);
    delay('Previous joint command', 'zeros(2, 1)', 'controlTs', [1031 186 1197 221]);
    delay('Previous gain ramp', '0', 'controlTs', [1066 237 1200 269]);
    buildVelocityControl([model '/Velocity PID and speed caps'], [1262 348 1453 493]);

    % STS position command and per-axis speed limits return to the plant rate.
    rate('Hold STS targets', 'imuTs', [1480 256 1575 290]);
    rate('Hold STS speed caps', 'imuTs', [1480 359 1575 393]);
    constant('STS plant parameters', ...
        '[imuTs; servoPositionTau; servoVelocityTau; encoderStep; jointLower; jointUpper]', ...
        [1448 538 1632 568]);
    fn('sts_servo_step', 'STS Mode 0 position plant', [1692 267 1880 467]);
    delay('Servo angle state', 'zeros(2, 1)', 'imuTs', [1905 270 2025 307]);
    delay('Servo velocity state', 'zeros(2, 1)', 'imuTs', [1905 365 2025 402]);
    block('Discontinuities/Quantizer', 'Servo encoder angle', [2072 266 2201 311], ...
        'QuantizationInterval', 'encoderStep');
    block('Discontinuities/Quantizer', 'Servo encoder speed', [2072 361 2201 406], ...
        'QuantizationInterval', 'encoderStep');

    block('Signal Routing/Demux', 'Split roll and pitch', [1525 138 1532 190], 'Outputs', '2');
    out('roll_cmd_rad', 1, [1590 132 1622 152]);
    out('pitch_cmd_rad', 2, [1590 180 1622 200]);
    out('camera_tilt_rad', 3, [644 35 675 55]);
    out('base_tilt_rad', 4, [360 22 392 42]);
    out('joint_feedback_rad', 5, [2237 276 2271 296]);
    out('joint_velocity_rad_s', 6, [2237 369 2271 389]);
    out('speed_limit_rad_s', 7, [1504 418 1540 438]);
    out('speed_reference_rad_s', 8, [1504 457 1540 477]);
    block('Sinks/Scope', 'Base and camera tilt rad', [674 296 744 344], 'NumInputPorts', '2');
    block('Sinks/Scope', 'Joint target and feedback rad', [2255 126 2324 174], 'NumInputPorts', '2');

    connections = {
        'Time/1', 'Base tilt/1';
        'Base roll and pitch/1', 'Base tilt/2';
        'Disturbance start/1', 'Base tilt/3';
        'Disturbance ramp/1', 'Base tilt/4';
        'Base tilt/1', 'Camera pose and MPU6050/1';
        'Servo angle state/1', 'Camera pose and MPU6050/2';
        'Previous camera pose/1', 'Camera pose and MPU6050/3';
        'IMU period/1', 'Camera pose and MPU6050/4';
        'Camera pose and MPU6050/4', 'Previous camera pose/1';
        'Camera pose and MPU6050/1', 'Complementary filter/1';
        'Camera pose and MPU6050/2', 'Complementary filter/2';
        'Previous down vector/1', 'Complementary filter/3';
        'IMU period/1', 'Complementary filter/4';
        'Complementary filter/1', 'Previous down vector/1';
        'Complementary filter/1', 'Gravity at 50 Hz/1';
        'Camera pose and MPU6050/2', 'Gyro at 50 Hz/1';
        'Gravity at 50 Hz/1', 'Leveling position targets/1';
        'Gyro at 50 Hz/1', 'Leveling position targets/2';
        'Encoder position at 50 Hz/1', 'Leveling position targets/3';
        'Previous joint command/1', 'Leveling position targets/4';
        'Previous gain ramp/1', 'Leveling position targets/5';
        'Leveling parameters/1', 'Leveling position targets/6';
        'Leveling position targets/1', 'Previous joint command/1';
        'Leveling position targets/2', 'Previous gain ramp/1';
        'Leveling position targets/1', 'Velocity PID and speed caps/1';
        'Encoder position at 50 Hz/1', 'Velocity PID and speed caps/2';
        'Encoder velocity at 50 Hz/1', 'Velocity PID and speed caps/3';
        'Leveling position targets/1', 'Hold STS targets/1';
        'Velocity PID and speed caps/1', 'Hold STS speed caps/1';
        'Hold STS targets/1', 'STS Mode 0 position plant/1';
        'Hold STS speed caps/1', 'STS Mode 0 position plant/2';
        'Servo angle state/1', 'STS Mode 0 position plant/3';
        'Servo velocity state/1', 'STS Mode 0 position plant/4';
        'STS plant parameters/1', 'STS Mode 0 position plant/5';
        'STS Mode 0 position plant/1', 'Servo angle state/1';
        'STS Mode 0 position plant/2', 'Servo velocity state/1';
        'Servo angle state/1', 'Servo encoder angle/1';
        'Servo velocity state/1', 'Servo encoder speed/1';
        'Servo encoder angle/1', 'Encoder position at 50 Hz/1';
        'Servo encoder speed/1', 'Encoder velocity at 50 Hz/1';
        'Leveling position targets/1', 'Split roll and pitch/1';
        'Split roll and pitch/1', 'roll_cmd_rad/1';
        'Split roll and pitch/2', 'pitch_cmd_rad/1';
        'Camera pose and MPU6050/3', 'camera_tilt_rad/1';
        'Base tilt/1', 'base_tilt_rad/1';
        'Servo encoder angle/1', 'joint_feedback_rad/1';
        'Servo encoder speed/1', 'joint_velocity_rad_s/1';
        'Velocity PID and speed caps/1', 'speed_limit_rad_s/1';
        'Velocity PID and speed caps/2', 'speed_reference_rad_s/1';
        'Base tilt/1', 'Base and camera tilt rad/1';
        'Camera pose and MPU6050/3', 'Base and camera tilt rad/2';
        'Hold STS targets/1', 'Joint target and feedback rad/1';
        'Servo encoder angle/1', 'Joint target and feedback rad/2';
    };
    for k = 1:size(connections, 1)
        add_line(model, connections{k, 1}, connections{k, 2}, 'autorouting', 'on');
    end
    % Log the estimated tilt separately from the simulated camera's true tilt.
    block('Sinks/To Workspace', 'Estimated tilt log', [892 174 1018 209], ...
        'VariableName', 'estimated_tilt_rad', 'SaveFormat', 'Timeseries');
    add_line(model, 'Complementary filter/2', 'Estimated tilt log/1', 'autorouting', 'on');

    set_param(model, 'SimulationCommand', 'update');
    save_system(model, modelFile);
catch err
    close_system(model, 0);
    rethrow(err);
end
runDemo = @runStabilizationDemo;

    function block(library, name, rect, varargin)
        add_block(['simulink/' library], [model '/' name], 'Position', rect, varargin{:});
    end

    function fn(file, name, rect)
        block('User-Defined Functions/MATLAB Function', name, rect);
        chart = find(get_param(model, 'Object'), '-isa', 'Stateflow.EMChart', 'Path', [model '/' name]);
        chart.VectorOutputs1D = true;
        chart.Script = embeddedChart(file);
    end

    function constant(name, value, rect)
        block('Sources/Constant', name, rect, 'Value', value);
    end

    function delay(name, initial, period, rect)
        block('Discrete/Unit Delay', name, rect, 'InitialCondition', initial, 'SampleTime', period);
    end

    function rate(name, period, rect)
        block('Signal Attributes/Rate Transition', name, rect, ...
            'OutPortSampleTimeOpt', 'Specify', 'OutPortSampleTime', period);
    end

    function out(name, port, rect)
        block('Ports & Subsystems/Out1', name, rect, 'Port', num2str(port));
    end
end

function [lower, upper, velocity] = readJointLimits(urdf)
document = xmlread(urdf);
joints = document.getElementsByTagName('joint');
names = {'roll_joint', 'pitch_joint'};
lower = nan(2, 1);
upper = nan(2, 1);
velocity = nan(2, 1);
for k = 0:joints.getLength()-1
    joint = joints.item(k);
    axis = find(strcmp(names, char(joint.getAttribute('name'))), 1);
    if isempty(axis) || ~strcmp(char(joint.getAttribute('type')), 'revolute')
        continue;
    end
    limits = joint.getElementsByTagName('limit');
    if limits.getLength() ~= 1
        error('Expected exactly one limit for %s.', names{axis});
    end
    limit = limits.item(0);
    lower(axis) = str2double(char(limit.getAttribute('lower')));
    upper(axis) = str2double(char(limit.getAttribute('upper')));
    velocity(axis) = str2double(char(limit.getAttribute('velocity')));
end
assert(all(isfinite([lower; upper; velocity])) && all(lower < 0) && ...
    all(upper > 0) && all(velocity > 0), 'Invalid roll or pitch joint limits in %s.', urdf);
end

function buildVelocityControl(system, position)
% Add the tunable inner velocity loop to the gimbal model.
add_block('built-in/Subsystem', system, 'Position', position);
Simulink.SubSystem.deleteContents(system);

in('Target position', 1, [20 52 50 72]);
in('Encoder position', 2, [20 95 50 115]);
in('Encoder velocity', 3, [20 138 50 158]);
block('Discrete/Unit Delay', 'Previous direction', [90 192 188 223], ...
    'InitialCondition', 'zeros(2,1)', 'SampleTime', 'controlTs');
constant('Linear tuning mode', 'velocityTuningMode', [75 254 188 286]);
constant('Speed limits', '[encoderStep; maxSpeedRadS]', [75 385 188 417]);
block('User-Defined Functions/MATLAB Function', 'Velocity reference and reset', [246 49 424 416]);
chart = find(get_param(bdroot(system), 'Object'), '-isa', 'Stateflow.EMChart', ...
    'Path', [system '/Velocity reference and reset']);
chart.VectorOutputs1D = true;
chart.Script = embeddedChart('velocity_reference');

splitNames = {'Speed reference', 'Speed feedback', 'Hold or reversal', 'Upper PID limit', 'Lower PID limit'};
for axisInput = 1:numel(splitNames)
    y = 30 + 60*axisInput;
    block('Signal Routing/Demux', splitNames{axisInput}, [469 y 477 y+33], 'Outputs', '2');
    wire(sprintf('Velocity reference and reset/%d', axisInput), [splitNames{axisInput} '/1']);
end

pid('Roll velocity PID', 'rollPid', [564 52 730 173]);
pid('Pitch velocity PID', 'pitchPid', [564 233 730 354]);

block('Sources/Step', 'Roll speed step', [35 516 91 546], ...
    'Time', '0.5', 'Before', '0', 'After', 'tuningSpeedRadS', 'SampleTime', 'controlTs');
block('Sources/Step', 'Pitch speed step', [35 576 91 606], ...
    'Time', '1.0', 'Before', '0', 'After', 'tuningSpeedRadS', 'SampleTime', 'controlTs');
block('Signal Routing/Mux', 'Tuning references', [141 510 147 612], 'Inputs', '2');
block('Signal Routing/Mux', 'Linear plant feedback', [995 475 1001 577], 'Inputs', '2');
block('Signal Routing/Mux', 'Position mode speed caps', [995 102 1001 286], 'Inputs', '2');
out('STS speed caps', 1, [1050 183 1080 203]);
out('Signed reference', 2, [520 400 550 420]);
block('Sinks/Scope', 'Velocity reference and feedback', [550 431 624 477], 'NumInputPorts', '2');
block('Sinks/To Workspace', 'PID speed feedback log', [602 508 759 543], ...
    'VariableName', 'pid_speed_feedback_rad_s', 'SaveFormat', 'Timeseries');

names = {'Roll', 'Pitch'};
for axis = 1:2
    name = names{axis};
    controller = [name ' velocity PID'];
    demand = [name ' speed demand'];
    cap = [name ' STS speed cap'];
    plant = [name ' linear speed plant'];
    y = 91 + 180*(axis-1);
    block('Math Operations/Sum', demand, [775 y 804 y+35], 'Inputs', '++');
    block('Discontinuities/Saturation', cap, [855 y 955 y+35], ...
        'LowerLimit', 'encoderStep', 'UpperLimit', 'maxSpeedRadS');
    yPlant = 456 + 73*(axis-1);
    block('Discrete/Discrete Transfer Fcn', plant, [798 yPlant 953 yPlant+38], ...
        'Numerator', '1-exp(-controlTs/servoVelocityTau)', ...
        'Denominator', '[1 -exp(-controlTs/servoVelocityTau)]', 'SampleTime', 'controlTs');

    ports = pidInputPorts([system '/' controller]);
    for signal = 1:numel(splitNames)
        wire(sprintf('%s/%d', splitNames{signal}, axis), sprintf('%s/%d', controller, ports(signal)));
    end
    wire(sprintf('Speed reference/%d', axis), [demand '/1']);
    wire([controller '/1'], [demand '/2']);
    wire([demand '/1'], [cap '/1']);
    wire([demand '/1'], [plant '/1']);
    wire([cap '/1'], sprintf('Position mode speed caps/%d', axis));
    wire([plant '/1'], sprintf('Linear plant feedback/%d', axis));
end

connections = {
    'Target position/1', 'Velocity reference and reset/1';
    'Encoder position/1', 'Velocity reference and reset/2';
    'Encoder velocity/1', 'Velocity reference and reset/3';
    'Previous direction/1', 'Velocity reference and reset/4';
    'Linear tuning mode/1', 'Velocity reference and reset/5';
    'Tuning references/1', 'Velocity reference and reset/6';
    'Linear plant feedback/1', 'Velocity reference and reset/7';
    'Speed limits/1', 'Velocity reference and reset/8';
    'Velocity reference and reset/7', 'Previous direction/1';
    'Velocity reference and reset/6', 'Signed reference/1';
    'Velocity reference and reset/1', 'Velocity reference and feedback/1';
    'Velocity reference and reset/2', 'Velocity reference and feedback/2';
    'Velocity reference and reset/2', 'PID speed feedback log/1';
    'Roll speed step/1', 'Tuning references/1';
    'Pitch speed step/1', 'Tuning references/2';
    'Position mode speed caps/1', 'STS speed caps/1';
};
for k = 1:size(connections, 1)
    wire(connections{k, 1}, connections{k, 2});
end

    function block(library, name, rect, varargin)
        add_block(['simulink/' library], [system '/' name], 'Position', rect, varargin{:});
    end

    function constant(name, value, rect)
        block('Sources/Constant', name, rect, 'Value', value, 'SampleTime', 'controlTs');
    end

    function in(name, port, rect)
        block('Ports & Subsystems/In1', name, rect, 'Port', num2str(port), 'PortDimensions', '2');
    end

    function out(name, port, rect)
        block('Ports & Subsystems/Out1', name, rect, 'Port', num2str(port));
    end

    function wire(from, to)
        add_line(system, from, to, 'autorouting', 'on');
    end

    function pid(name, gains, rect)
        block('Discrete/Discrete PID Controller (2DOF)', name, rect, ...
            'Controller', 'PID', 'Form', 'Parallel', 'SampleTime', 'controlTs', ...
            'P', [gains '(1)'], 'I', [gains '(2)'], 'D', [gains '(3)'], ...
            'b', '1', 'c', '0', 'N', 'velocityFilterN', 'UseKiTs', 'off', ...
            'UseFilter', 'on', 'IntegratorMethod', 'Forward Euler', 'FilterMethod', 'Backward Euler', ...
            'ExternalReset', 'level', 'IgnoreLimit', 'on', ...
            'LimitOutput', 'on', 'SatLimitsSource', 'external', ...
            'AntiWindupMode', 'clamping', 'LinearizeAsGain', 'on');
    end
end

function ports = pidInputPorts(blockPath)
% Resolve the active masked input blocks when the library exposes their names.
handles = get_param(blockPath, 'PortHandles');
assert(numel(handles.Inport) == 5, 'Unexpected input count for %s.', blockPath);
aliases = {{'ref', 'reference', 'r'}, {'feedback', 'y', 'measurement'}, ...
           {'reset', 'rst'}, {'up', 'upper', 'upperlimit'}, {'lo', 'lower', 'lowerlimit'}};
inputBlocks = find_system(blockPath, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
    'SearchDepth', 1, 'BlockType', 'Inport');
ports = zeros(1, 5);
for k = 1:numel(inputBlocks)
    name = lower(regexprep(get_param(inputBlocks{k}, 'Name'), '[^a-zA-Z]', ''));
    for role = 1:numel(aliases)
        if any(strcmp(aliases{role}, name))
            ports(role) = str2double(get_param(inputBlocks{k}, 'Port'));
        end
    end
end
if ~isequal(sort(ports), 1:5)
    % The documented external port order for this PID block configuration.
    ports = 1:5; % Ref, Feedback, Reset, up, lo.
end
end

function [result, summary] = runStabilizationDemo(model)
% Simulate the open model and check the default disturbance case.
pidLoop = [model '/Velocity PID and speed caps'];
assert(getSimulinkBlockHandle([pidLoop '/Roll velocity PID']) > 0 && ...
       getSimulinkBlockHandle([pidLoop '/Pitch velocity PID']) > 0, ...
    'This model predates the native PID blocks. Build a fresh model in a new folder.');
ws = get_param(model, 'ModelWorkspace');
assert(~getVariable(ws, 'velocityTuningMode'), ...
    'Set velocityTuningMode to false before running the nonlinear stabilization demo.');

result = sim(model);
outputs = result.yout;
rollCommand = outputSamples(outputs, 1);
pitchCommand = outputSamples(outputs, 2);
[cameraTilt, times] = outputSamples(outputs, 3);
baseTilt = outputSamples(outputs, 4);
caps = outputSamples(outputs, 7);
lower = getVariable(ws, 'jointLower');
upper = getVariable(ws, 'jointUpper');
maxSpeed = getVariable(ws, 'maxSpeedRadS');

assert(all(isfinite([rollCommand(:); pitchCommand(:); cameraTilt(:); caps(:)])), ...
    'The model returned nonfinite position, tilt, or speed outputs.');
assert(all(rollCommand >= lower(1) - 1e-9 & rollCommand <= upper(1) + 1e-9) && ...
       all(pitchCommand >= lower(2) - 1e-9 & pitchCommand <= upper(2) + 1e-9), ...
    'A joint position command exceeded the configured travel.');
assert(all(caps(:) >= -1e-9 & caps(:) <= maxSpeed + 1e-9), ...
    'A speed limit exceeded the configured speed cap.');

summary.finalBaseTiltRad = baseTilt(end, :);
summary.finalJointCommandRad = [rollCommand(end), pitchCommand(end)];
summary.finalCameraTiltRad = cameraTilt(end, :);
summary.lastSecondPeakTiltRad = max(abs(cameraTilt(times >= times(end) - 1, :)), [], 1);
assert(all(abs(summary.finalBaseTiltRad) > 0.05), ...
    'Both test disturbances should still be applied at the end of the run.');
assert(all(summary.finalJointCommandRad .* summary.finalBaseTiltRad < 0), ...
    'The joint commands should oppose the corresponding base disturbances.');
assert(all(summary.lastSecondPeakTiltRad < 0.02), ...
    'The default case should settle within 0.02 rad on both axes.');
fprintf('Final roll/pitch command: [%+.4f, %+.4f] rad\n', summary.finalJointCommandRad);
fprintf('Peak camera tilt in the last second: [%.4f, %.4f] rad\n', summary.lastSecondPeakTiltRad);
end

function [samples, time] = outputSamples(outputs, index)
signal = outputs.getElement(index);
time = signal.Values.Time;
values = signal.Values.Data;
if signal.Values.IsTimeFirst
    samples = reshape(values, numel(time), []);
else
    samples = reshape(values, [], numel(time)).';
end
end

function source = embeddedChart(name)
% Supply the MATLAB Function block bodies from this builder.
switch name
    case 'base_disturbance'
        lines = {
            'function tilt = base_disturbance(t, amplitude, startTime, rampTime)';
            '% Smooth independent roll and pitch disturbances that remain applied.';
            'progress = min(1, max(0, (t - startTime) ./ rampTime));';
            'tilt = amplitude .* (0.5 - 0.5 * cos(pi * progress));';
            'end';
        };
    case 'camera_imu'
        lines = {
            'function [accelerationG, gyroRadS, tiltRad, pose] = camera_imu(baseTilt, jointRad, previousPose, Ts)';
            '% Ideal accelerometer and gyro on the inner link of the V4 roll-pitch gimbal.';
            '% At neutral, the roll axis is X and the pitch axis is Y in imu_link.';
            'pose = rotateY(baseTilt(2)) * rotateX(baseTilt(1) + jointRad(1)) * rotateY(jointRad(2));';
            'accelerationG = pose.'' * [0; 0; 1];';
            '';
            '% The antisymmetric part of the relative rotation gives body angular rate.';
            'relative = previousPose.'' * pose;';
            'gyroRadS = [relative(3,2) - relative(2,3);';
            '            relative(1,3) - relative(3,1);';
            '            relative(2,1) - relative(1,2)] / (2 * Ts);';
            'tiltRad = [atan2(accelerationG(2), accelerationG(3));';
            '           atan2(-accelerationG(1), hypot(accelerationG(2), accelerationG(3)))];';
            'end';
            '';
            'function pose = rotateX(angle)';
            'c = cos(angle);';
            's = sin(angle);';
            'pose = [1, 0, 0; 0, c, -s; 0, s, c];';
            'end';
            '';
            'function pose = rotateY(angle)';
            'c = cos(angle);';
            's = sin(angle);';
            'pose = [c, 0, s; 0, 1, 0; -s, 0, c];';
            'end';
        };
    case 'estimate_gravity'
        lines = {
            'function [estimatedDown, tiltRad] = estimate_gravity(accelerationG, gyroRadS, previousDown, Ts)';
            '% Same gravity-vector complementary filter as the ESP32 after level calibration.';
            'accelerationG = accelerationG(:);';
            'gyroRadS = gyroRadS(:);';
            'previousDown = previousDown(:);';
            'predictedDown = previousDown + Ts * cross(previousDown, gyroRadS);';
            'estimatedDown = predictedDown / norm(predictedDown);';
            'accelNorm = norm(accelerationG);';
            'if accelNorm >= 0.90 && accelNorm <= 1.10';
            '    correction = Ts / (0.40 + Ts);';
            '    blended = (1 - correction) * estimatedDown - correction * accelerationG / accelNorm;';
            '    estimatedDown = blended / norm(blended);';
            'end';
            'tiltRad = [atan2(-estimatedDown(2), -estimatedDown(3));';
            '           atan2(estimatedDown(1), hypot(estimatedDown(2), estimatedDown(3)))];';
            'end';
        };
    case 'level_targets'
        lines = {
            'function [targetRad, ramp] = level_targets(down, gyroRadS, jointRad, previousTarget, previousRamp, params)';
            '% The camera loop produces joint positions, with speed limiting in the next loop.';
            'params = params(:);';
            'Ts = params(1);';
            'positionGain = params(2);';
            'rateDamping = params(3);';
            'maxSpeed = params(4);';
            'lower = params(5:6);';
            'upper = params(7:8);';
            '';
            'pitch = jointRad(2);';
            'axesInCamera = [cos(pitch), 0; 0, 1; sin(pitch), 0];';
            'tiltCorrection = cross([0; 0; -1], down(:));';
            'ramp = min(1, previousRamp + Ts);';
            'desired = jointRad(:) + ramp * (axesInCamera.'' * (positionGain * tiltCorrection - rateDamping * gyroRadS(:)));';
            'slew = maxSpeed * Ts;';
            'rateLimited = min(previousTarget(:) + slew, max(previousTarget(:) - slew, desired));';
            'targetRad = min(upper, max(lower, rateLimited));';
            'end';
        };
    case 'velocity_reference'
        lines = {
            'function [ref, feedback, reset, upper, lower, signedRef, direction] = velocity_reference( ...';
            '    targetRad, jointRad, jointVel, previousDirection, tuneMode, tuneRef, tuneVel, params)';
            '% Adapt signed gimbal motion to the positive STS position-mode speed cap.';
            'encoderStep = params(1);';
            'maxSpeed = params(2);';
            '';
            'if tuneMode';
            '    % The linear speed plant is signed and has a nonzero gain around rest.';
            '    ref = tuneRef(:);';
            '    feedback = tuneVel(:);';
            '    direction = ones(2, 1);';
            '    reset = false(2, 1);';
            '    lower = -maxSpeed - ref;';
            'else';
            '    remaining = targetRad(:) - jointRad(:);';
            '    moving = abs(remaining) >= encoderStep;';
            '    direction = sign(remaining) .* moving;';
            '    ref = min(maxSpeed, abs(remaining) / 0.20) .* moving;';
            '    feedback = direction .* jointVel(:);';
            '    reset = ~moving | direction ~= previousDirection(:);';
            '    lower = -ref;';
            'end';
            '';
            '% The PID produces a correction added to the speed reference. Subtracting';
            '% feedforward from the saturation limits lets the PID clamp its integrator.';
            'upper = maxSpeed - ref;';
            'signedRef = direction .* ref;';
            'end';
        };
    case 'sts_servo_step'
        lines = {
            'function [nextPosition, nextVelocity] = sts_servo_step(targetRad, speedCapRadS, position, velocity, params)';
            '% Approximate STS Mode 0 tracking with encoder quantization and two response time constants.';
            'params = params(:);';
            'position = position(:);';
            'velocity = velocity(:);';
            'Ts = params(1);';
            'positionTau = params(2);';
            'velocityTau = params(3);';
            'encoderStep = params(4);';
            'lower = params(5:6);';
            'upper = params(7:8);';
            '';
            'target = min(upper, max(lower, encoderStep * round(targetRad(:) / encoderStep)));';
            'cap = encoderStep * max(1, floor(speedCapRadS(:) / encoderStep + 1e-10));';
            'remaining = target - position;';
            'wantedVelocity = min(cap, max(-cap, remaining / positionTau));';
            'nextVelocity = velocity + (1 - exp(-Ts / velocityTau)) * (wantedVelocity - velocity);';
            'nextPosition = min(upper, max(lower, position + Ts * nextVelocity));';
            '';
            'for axis = 1:2';
            '    if remaining(axis) * (target(axis) - nextPosition(axis)) <= 0';
            '        nextPosition(axis) = target(axis);';
            '        nextVelocity(axis) = 0;';
            '    elseif (nextPosition(axis) == lower(axis) && nextVelocity(axis) < 0) || ...';
            '            (nextPosition(axis) == upper(axis) && nextVelocity(axis) > 0)';
            '        nextVelocity(axis) = 0;';
            '    end';
            'end';
            'end';
        };
    otherwise
        error('Unknown gimbal chart %s.', name);
end
source = sprintf('%s\n', lines{:});
end
