function run_simulink_batch(paramsFile, outFile, noiseProfileFile, fastMode)

if nargin < 3
    noiseProfileFile = fullfile(fileparts(mfilename('fullpath')), 'noise_profile.json');
end
if nargin < 4
    fastMode = false;
end

params = jsondecode(fileread(paramsFile));
noise = loadNoiseProfile(noiseProfileFile);

mission.mdl = "SimulinkModel";
open_system(mission.mdl);

w_earth = [0; 0; 7.2921159 * 10^(-5)];

pod_kf_initial_P = [1e2; 1e2; 1e2; 1e2; 1e2; 1e2];
nav_mekf_initial_P = [1e-2; 1e-2; 1e-2];
R_mag = diag([1; 2; 3]);
R_sun = diag([1; 2; 3]);

mission.StartDate = datetime(2025,1,1,12,0,0);

if isfield(params, 'duration_hours')
    mission.Duration = hours(params.duration_hours);
else
    mission.Duration = hours(0.025);
end

clock_drift_rate = 0.5;

sensor_names = ["gyro", "magnetometer", "sun_sensor", "star_tracker", "gps", "clock"];
noise_var_names = strings(1, numel(sensor_names));
for k = 1:numel(sensor_names)
    key = sensor_names(k);
    var_name = key + "_noise";
    noise_var_names(k) = var_name;
    if isfield(noise.sensors, key)
        assignin('base', char(var_name), noise.sensors.(key));
    else
        assignin('base', char(var_name), struct());
    end
end

gyroBlk = mission.mdl + "/Embedded Computer/Sensors/Create Gyro/Three-axis Gyroscope";
g = struct();
if isfield(noise.sensors, 'gyro')
    g = noise.sensors.gyro;
end
gyroBiasRadPerSec = 0;
gyroNoiseStdRadPerSec = 0;
if isfield(g, 'bias') && isfield(g.bias, 'value') && noiseFieldActive(g.bias.value)
    gyroBiasRadPerSec = deg2rad(g.bias.value);
end
if isfield(g, 'white_noise') && isfield(g.white_noise, 'std_dev') && ...
        noiseFieldActive(g.white_noise.std_dev)
    gyroNoiseStdRadPerSec = deg2rad(g.white_noise.std_dev);
end
set_param(gyroBlk, ...
    'g_bias', mat2str(repmat(gyroBiasRadPerSec, 1, 3)), ...
    'g_pow', mat2str(repmat(gyroNoiseStdRadPerSec^2, 1, 3)));
if gyroNoiseStdRadPerSec > 0
    set_param(gyroBlk, 'g_rand', 'on');
else
    set_param(gyroBlk, 'g_rand', 'off');
end

applySensorNoise(mission, noise);
disableGeomagCacheZeroCrossings(mission.mdl);

mission.Satellite.blk = mission.mdl + "/Dynamics/Spacecraft Dynamics";
mission.Satellite.SemiMajorAxis  = params.semi_major_axis_m;
mission.Satellite.Eccentricity   = params.eccentricity;
mission.Satellite.Inclination    = params.inclination_deg;
mission.Satellite.ArgOfPeriapsis = params.arg_periapsis_deg;
mission.Satellite.RAAN           = params.raan_deg;
mission.Satellite.TrueAnomaly    = params.true_anomaly_deg;

if isfield(params, 'initial_quaternion')
    q0 = reshape(params.initial_quaternion, 1, 4);
    mission.Satellite.q0 = q0 / norm(q0);
else
    random_quat = rand(1, 4);
    mission.Satellite.q0 = random_quat / norm(random_quat);
end

initial_q_IB = mission.Satellite.q0;

if isfield(params, 'tumble_rate_deg_s')
    mission.Satellite.pqr = reshape(params.tumble_rate_deg_s, 1, 3);
else
    mission.Satellite.pqr = [10, 5, 2.5];
end

mass = 0.25;
inertia_tensor = [0.2273, 0, 0; 0, 0.2273, 0; 0, 0, .0040];

set_param(mission.Satellite.blk, ...
    "startDate",      string(juliandate(mission.StartDate)), ...
    "stateFormatNum", "Orbital elements", ...
    "orbitType",      "Keplerian", ...
    "semiMajorAxis",  string(mission.Satellite.SemiMajorAxis), ...
    "eccentricity",   string(mission.Satellite.Eccentricity), ...
    "inclination",    string(mission.Satellite.Inclination), ...
    "raan",           string(mission.Satellite.RAAN), ...
    "argPeriapsis",   string(mission.Satellite.ArgOfPeriapsis), ...
    "trueAnomaly",    string(mission.Satellite.TrueAnomaly));
set_param(mission.Satellite.blk, ...
    "attitudeFormat", "Quaternion", ...
    "attitudeFrame",  "ICRF", ...
    "attitude",       mat2str(mission.Satellite.q0), ...
    "attitudeRate",   mat2str(mission.Satellite.pqr));

if fastMode
    gravityModel = "Point-mass";
    gravityDegree = "2";
    useEOPs = "off";
    simulationMode = "normal";
    solverName = "ode15s";
    zeroCrossAlgorithm = "Adaptive";
    ignoredZeroCrossingDiagnostic = "warning";
    relativeTolerance = "1e-2";
    absoluteTolerance = "1e-3";
    maximumStep = "1.0";
    minimumStep = "0.0002";
    eopBlocks = find_system(mission.mdl, "LookUnderMasks", "all", ...
        "FollowLinks", "on", "BlockType", "EOParameters");
    for k = 1:numel(eopBlocks)
        set_param(eopBlocks{k}, "action", "None");
    end
    set_param(mission.mdl + "/Embedded Computer/Navigation", "Commented", "on");
    set_param(mission.mdl + "/Embedded Computer/To Workspace1", "Commented", "on");
else
    gravityModel = "Spherical harmonics";
    gravityDegree = "120";
    if isfield(params, 'gravity_degree')
        requestedDegree = params.gravity_degree;
        if ~isnumeric(requestedDegree) || ~isscalar(requestedDegree) || ...
                ~isfinite(requestedDegree) || requestedDegree ~= fix(requestedDegree) || ...
                requestedDegree < 2 || requestedDegree > 120
            error('run_simulink_batch:gravityDegree', ...
                'gravity_degree must be an integer from 2 through 120.');
        end
        gravityDegree = string(requestedDegree);
    end
    useEOPs = "on";
    simulationMode = "normal";
    solverName = "VariableStepAuto";
    relativeTolerance = "0.5e-5";
    absoluteTolerance = "1e-5";
    maximumStep = "0.1";
    minimumStep = "0.0001";
    zeroCrossAlgorithm = "Adaptive";
    ignoredZeroCrossingDiagnostic = "warning";
    eopBlocks = find_system(mission.mdl, "LookUnderMasks", "all", ...
        "FollowLinks", "on", "BlockType", "EOParameters");
    for k = 1:numel(eopBlocks)
        set_param(eopBlocks{k}, "action", "None");
    end

end

set_param(mission.Satellite.blk, ...
    "gravityModel", gravityModel, ...
    "earthSH",      "EGM2008", ...
    "shDegree",     gravityDegree, ...
    "useEOPs",      useEOPs, ...
    "eopFile",      "aeroiersdata.mat");

set_param(mission.Satellite.blk, "useGravGrad", "on");

set_param(mission.mdl, ...
    "SimulationMode", simulationMode, ...
    "SolverType", "Variable-step", ...
    "SolverName", solverName, ...
    "RelTol",     relativeTolerance, ...
    "AbsTol",     absoluteTolerance, ...
    "MaxStep",    maximumStep, ...
    "MinStep",    minimumStep, ...
    "ZeroCrossAlgorithm", zeroCrossAlgorithm, ...
    "IgnoredZcDiagnostic", ignoredZeroCrossingDiagnostic, ...
    "StopTime",   string(seconds(mission.Duration)));

set_param(mission.mdl, ...
    "SaveOutput", "on", ...
    "OutputSaveName", "yout", ...
    "SaveFormat", "Dataset", ...
    "DatasetSignalFormat", "timetable", ...
    "VisualizeSimOutput", "off", ...
    "SignalLogging", "off", ...
    "DSMLogging", "off");

base_vars = {'mission', 'w_earth', 'pod_kf_initial_P', 'nav_mekf_initial_P', ...
    'R_mag', 'R_sun', 'clock_drift_rate', 'mass', 'inertia_tensor', 'initial_q_IB'};
for k = 1:numel(base_vars)
    assignin('base', base_vars{k}, eval(base_vars{k}));
end

mission.SimOutput = sim(mission.mdl);

assignin('base', 'mission', mission);

tout = mission.SimOutput.tout;
yout = mission.SimOutput.yout;
orbit_params = params;

[outDir, ~, ~] = fileparts(outFile);
if ~isempty(outDir) && ~exist(outDir, 'dir')
    mkdir(outDir);
end

if fastMode
    save(outFile, 'tout', 'yout', 'orbit_params', '-v7.3');
else
    nav_mekf_time         = mission.SimOutput.navigation.nav_mekf.mekf.state.Time;
    nav_mekf_state        = squeeze(mission.SimOutput.navigation.nav_mekf.mekf.state.Data)';
    nav_mekf_P            = squeeze(mission.SimOutput.navigation.nav_mekf.mekf.P.Data);

    nav_rawdog_triad_time  = mission.SimOutput.navigation.nav_mekf.rawdog_triad.state.Time;
    nav_rawdog_triad_state = squeeze(mission.SimOutput.navigation.nav_mekf.rawdog_triad.state.Data)';
    nav_rawdog_triad_P     = squeeze(mission.SimOutput.navigation.nav_mekf.rawdog_triad.P.Data);

    nav_rawdog_prop_time   = mission.SimOutput.navigation.nav_mekf.rawdog_prop.state.Time;
    nav_rawdog_prop_state  = squeeze(mission.SimOutput.navigation.nav_mekf.rawdog_prop.state.Data)';
    nav_rawdog_prop_P      = squeeze(mission.SimOutput.navigation.nav_mekf.rawdog_prop.P.Data);

    nav_od_kf_time         = mission.SimOutput.navigation.od_kf.state.Time;
    nav_od_kf_state        = squeeze(mission.SimOutput.navigation.od_kf.state.Data)';
    nav_od_kf_P            = squeeze(mission.SimOutput.navigation.od_kf.P.Data);

    save(outFile, 'tout', 'yout', 'orbit_params', ...
        'nav_mekf_time', 'nav_mekf_state', 'nav_mekf_P', ...
        'nav_rawdog_triad_time', 'nav_rawdog_triad_state', 'nav_rawdog_triad_P', ...
        'nav_rawdog_prop_time', 'nav_rawdog_prop_state', 'nav_rawdog_prop_P', ...
        'nav_od_kf_time', 'nav_od_kf_state', 'nav_od_kf_P', ...
        '-v7.3');
end

fprintf('Saved results for "%s" to %s\n', params.name, outFile);

close_system(mission.mdl, 0);
evalin('base', ['clear ' strjoin(base_vars, ' ') ' ' strjoin(cellstr(noise_var_names), ' ') ';']);

end

function disableGeomagCacheZeroCrossings(model)
blocks = find_system(model, "LookUnderMasks", "all", ...
    "FollowLinks", "on", "BlockType", "RelationalOperator");
isGeomagCacheBlock = contains(blocks, "World Magnetic Model") & ...
    contains(blocks, "geomag") & ...
    (contains(blocks, "Has longitude changed") | ...
     contains(blocks, "Has altitude or latitude changed"));
blocks = blocks(isGeomagCacheBlock);

if isempty(blocks)
    error('run_simulink_batch:geomagCacheBlocksNotFound', ...
        'Could not find the World Magnetic Model coordinate-cache comparison blocks.');
end

for k = 1:numel(blocks)
    set_param(blocks{k}, "ZeroCross", "off");
end
end
