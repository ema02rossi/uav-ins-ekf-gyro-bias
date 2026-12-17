%==========================================================================
% INERTIAL NAVIGATION SYSTEM FOR AN UAV MISSION, GPS/MAG-AIDED INS
%==========================================================================

clear; close all; clc;

%----------------------------------------------------------------------
% Paths
%----------------------------------------------------------------------
addpath('transformations');
addpath('simulink_functions');

%----------------------------------------------------------------------
% Load trajectory
%----------------------------------------------------------------------
load("trajData.mat","trajData");

%----------------------------------------------------------------------
% RNG seed control
%----------------------------------------------------------------------
rng('shuffle');
answer = 'N';

switch upper(answer)
    case 'Y'
        seed = randi(1e9);
    otherwise
        seed = 0;
end

seed_gyro    = seed + (0:2).';
seed_acc     = seed + (3:5).';
seed_mag     = seed + (6:8).';
seed_GPS_llh = seed + (9:11).';
seed_GPS_vel = seed + (12:14).';

%----------------------------------------------------------------------
% Flags
%----------------------------------------------------------------------
flag_EKF       = true;

flag_MAG       = true;
flag_GPS_pos   = true;
flag_GPS_vel   = true;

flag_ideal_MAG = false;
flag_ideal_GPS = false;

flag_sottrai   = true;
flag_mech_meas = true;

%----------------------------------------------------------------------
% Initial conditions from trajectory
%----------------------------------------------------------------------
Theta_n_0 = trajData.eul(1,:).';
v_n_0     = trajData.v_n(1,:).';
p_llh_0   = trajData.llh(1,:).';

t_f = trajData.t(end);

if t_f > 300
    error('t_f should be < 300 s');
end

%======================================================================
% PARAMETERS
%======================================================================

%----------------------------------------------------------------------
% Earth model, WGS84
%----------------------------------------------------------------------
par_Earth.r_e      = 6378137.0;                 % [m]
par_Earth.omega_ie = 7.292115e-5;               % [rad/s]
par_Earth.f        = 1/298.257223563;           % [-]
par_Earth.epsilon  = 0.0818191908426;           % [-]
par_Earth.g_WGS_0  = 9.7803267714;              % [m/s^2]
par_Earth.g_WGS_1  = 0.00193185138639;          % [-]
par_Earth.m        = 0.00344978650684;          % [-]

% Mean normal gravity used by your trajectory generator
par_Earth.g        = 9.7976446561;              % [m/s^2]

% Magnetic field in NED [T], Pisa-like
par_Earth.B_n = [23.5681; 1.5440; 41.0418]*1e-6;

%----------------------------------------------------------------------
% Sampling frequencies
%----------------------------------------------------------------------
f_IMU = 200;                                    % [Hz]
f_mag = 50;                                     % [Hz]
f_GPS = 5;                                      % [Hz]

%----------------------------------------------------------------------
% IMU sensor errors
%----------------------------------------------------------------------

% Accelerometer white noise density
sigma_acc = 0.03 * ones(3,1);                   % [m/s^2/sqrt(Hz)]

% Gyro white noise density
sigma_gyro = deg2rad(0.02) * ones(3,1);         % [rad/s/sqrt(Hz)]

% Gyroscope bias
bias_gyro_true_deg_s = [0.5; -0.3; 0.2];      % deg/s
bias_gyro_true = deg2rad(bias_gyro_true_deg_s); % rad/s     

%----------------------------------------------------------------------
% Magnetometer errors
%----------------------------------------------------------------------

sigma_mag = 0.5e-6 * ones(3,1);                 % [T]

B_norm = norm(par_Earth.B_n);

% Since EKF uses normalized magnetic vector by default,
% use dimensionless equivalent magnetometer noise.
sigma_mag_norm = sigma_mag / B_norm;            % [-]

%----------------------------------------------------------------------
% GPS errors
%
% IMPORTANT:
% The EKF receives GPS position directly as:
%
%   p_llh_GPS = [lat; lon; h]
%
% Therefore the GPS position noise must be:
%
%   sigma_GPS_llh = [sigma_lat_rad;
%                    sigma_lon_rad;
%                    sigma_h_m]
%
% not a NED-meter covariance.
%----------------------------------------------------------------------

lat0 = p_llh_0(1);
h0   = p_llh_0(3);

% Local WGS84 radii at initial latitude
a  = par_Earth.r_e;
f  = par_Earth.f;
e2 = f*(2 - f);

s0  = sin(lat0);
den = sqrt(1 - e2*s0*s0);

RN0 = a/den;
RM0 = a*(1 - e2)/(den^3);

cos_lat0_safe = max(abs(cos(lat0)), 1e-9);

% Physically meaningful GPS position 1-sigma values in meters
sigma_GPS_N_m = 1.5;                             % [m]
sigma_GPS_E_m = 1.5;                             % [m]
sigma_GPS_h_m = 3.0;                             % [m]

% Converted to LLH measurement noise
sigma_GPS_lat = sigma_GPS_N_m / (RM0 + h0);      % [rad]
sigma_GPS_lon = sigma_GPS_E_m / ((RN0 + h0)*cos_lat0_safe); % [rad]
sigma_GPS_h   = sigma_GPS_h_m;                   % [m]

sigma_GPS_llh = [sigma_GPS_lat;
                 sigma_GPS_lon;
                 sigma_GPS_h];

% GPS velocity noise, already in NED
sigma_GPS_vel = [0.08; 0.08; 0.12];              % [m/s]

%======================================================================
% NAVIGATION FILTER PARAMETERS
%======================================================================

par_NF = struct();

par_NF.par_Earth = par_Earth;

%----------------------------------------------------------------------
% Flags
%----------------------------------------------------------------------
par_NF.flag_EKF       = flag_EKF;
par_NF.flag_MAG       = flag_MAG;
par_NF.flag_GPS_pos   = flag_GPS_pos;
par_NF.flag_GPS_vel   = flag_GPS_vel;
par_NF.flag_sottrai   = flag_sottrai;

par_NF.flag_MAG_normalize = true;

par_NF.reset_EKF = false;

%----------------------------------------------------------------------
% Initial nominal state
%----------------------------------------------------------------------
par_NF.Theta_n_0 = Theta_n_0;
par_NF.v_n_0     = v_n_0;
par_NF.p_llh_0   = p_llh_0;

%----------------------------------------------------------------------
% Initial EKF error-state estimates
%----------------------------------------------------------------------
par_NF.delta_Theta_0 = [0; 0; 0];
par_NF.delta_v_n_0   = [0; 0; 0];
par_NF.delta_p_0     = [0; 0; 0];

par_NF.bias_gyro_0 = [0; 0; 0];

%----------------------------------------------------------------------
% Sample times / aiding rates
%----------------------------------------------------------------------
par_NF.T_IMU = 1/f_IMU;
par_NF.f_MAG = f_mag;
par_NF.f_GPS = f_GPS;

%----------------------------------------------------------------------
% Process noise
%----------------------------------------------------------------------
par_NF.sigma_g = sigma_gyro;                     % [rad/s/sqrt(Hz)]
par_NF.sigma_a = sigma_acc;                      % [m/s^2/sqrt(Hz)]

% Acc bias random walk
par_NF.sigma_bg_rw = 2e-4 * ones(3,1);           % [m/s^2/sqrt(Hz)]

%----------------------------------------------------------------------
% Measurement noise
%----------------------------------------------------------------------

% Magnetometer reference field in NED
par_NF.mag_n_ref = par_Earth.B_n;

% Magnetometer noise.
% Since flag_MAG_normalize = true, this is dimensionless.
par_NF.sigma_MAG = sigma_mag_norm;               % [-]

% GPS position noise directly in LLH
par_NF.sigma_GPS_llh = sigma_GPS_llh;            % [rad; rad; m]

% GPS velocity noise in NED
par_NF.sigma_GPS_vel = sigma_GPS_vel;            % [m/s]

%======================================================================
% INITIAL COVARIANCE P0
%======================================================================

% Initial attitude uncertainty
sig_att0 = deg2rad(5);                           % [rad]

% Initial velocity uncertainty
sig_vel0 = 1.0;                                  % [m/s]

% Initial position uncertainty, physically selected in meters first
sig_pos_N0 = 10.0;                               % [m]
sig_pos_E0 = 10.0;                               % [m]
sig_pos_h0 = 15.0;                               % [m]

% Converted to LLH because the EKF position error state is LLH
sig_lat0 = sig_pos_N0 / (RM0 + h0);              % [rad]
sig_lon0 = sig_pos_E0 / ((RN0 + h0)*cos_lat0_safe); % [rad]
sig_h0   = sig_pos_h0;                           % [m]

% Initial gyroscope bias uncertainty
sig_bg0 = 0.1;                                  % [m/s^2]

par_NF.P0 = diag([sig_att0^2*ones(3,1);
                  sig_vel0^2*ones(3,1);
                  sig_lat0^2;
                  sig_lon0^2;
                  sig_h0^2;
                  sig_bg0^2*ones(3,1)]);

%======================================================================
% SIMULATION SETUP
%======================================================================

%----------------------------------------------------------------------
% Build Simulink timeseries from trajData
%----------------------------------------------------------------------
ts_Ts = trajData.t(2) - trajData.t(1);

ts_llh        = timeseries(trajData.llh,        trajData.t);
ts_v_n        = timeseries(trajData.v_n,        trajData.t);
ts_eul        = timeseries(trajData.eul,        trajData.t);
ts_omega_ib_b = timeseries(trajData.omega_ib_b, trajData.t);
ts_f_ib_b     = timeseries(trajData.f_ib_b,     trajData.t);

% Constant magnetic field reference in NED, useful for sensor block
B_n_array = repmat(par_Earth.B_n.', length(trajData.t), 1);
ts_B_n    = timeseries(B_n_array, trajData.t);

% Truth GPS signals for GPS sensor subsystem
ts_GPS_llh_true = ts_llh;
ts_GPS_v_n_true = ts_v_n;

%----------------------------------------------------------------------
% Configure Simulink model
%----------------------------------------------------------------------
model = 'UAV_INS';
load_system(model);
set_param(model,'StopTime','t_f');

% Create buses expected by the model
sim_bus.par_Earth_bus = par_Earth;
sim_bus.par_NF_bus    = par_NF;
Simulink.Bus.createObject(sim_bus);

%----------------------------------------------------------------------
% Run Simulink
%----------------------------------------------------------------------
disp('Running simulation...');
sim_out = sim(model,'ReturnWorkspaceOutputs','on');
disp('Simulation finished.');

%======================================================================
% RESULTS
%======================================================================
plot_script;