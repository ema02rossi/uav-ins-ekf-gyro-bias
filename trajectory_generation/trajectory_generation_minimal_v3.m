%% trajectory_generation_minimal_v3.m
% Minimal trajectory generator for INS simulation
%
% OUTPUT (saved in trajData.mat):
%   trajData.t          [N x 1]   s
%   trajData.llh        [N x 3]   [rad rad m]  (lat lon h)
%   trajData.llh_raw    [N x 3]   [rad rad m]
%   trajData.v_n        [N x 3]   m/s (NED)
%   trajData.v_raw      [N x 3]   m/s
%   trajData.eul        [N x 3]   rad [roll pitch yaw] (3-2-1 / ZYX)
%   trajData.omega_ib_b [N x 3]   rad/s (body)
%   trajData.f_ib_b     [N x 3]   m/s^2 (specific force, body)
%   trajData.a_n        [N x 3]   m/s^2 (NED)
%
% All outputs are INS-ready:
%   - radians everywhere
%   - NED frame
%   - body frame x-fwd y-right z-down
%% trajectory_generation_minimal_v3_fixed.m
% INS-ready trajectory generator:
%  - trajData.llh, llh_raw in [rad rad m]
%  - trajData.eul in [roll pitch yaw] rad
%  - Uses DEG only internally where your trasf_* functions likely require it

%% -------------------- Options --------------------
use_filtered_acc = true;
fc    = 1;        % Hz
order = 100;      % FIR order
g0    = 9.80665;  % m/s^2

saveFile = "trajData.mat";

%% -------------------- Build geoTrajectory --------------------
traj = geoTrajectory(waypoints_geod(:,2:4), ...
    TimeOfArrival = waypoints_geod(:,1), ...
    Orientation   = quaternion(waypoints_geod(:,5:7),"eulerd","ZYX","frame"), ...
    SampleRate    = 1/ST);

tInfo = waypointInfo(traj);
t_end = tInfo.TimeOfArrival(end);

%% -------------------- Sample trajectory --------------------
traj.reset();
t = (0:ST:(t_end - ST))';
N = numel(t);

llh_raw_deg = zeros(N,3);            % [deg deg m]
q_nb        = quaternion.zeros(N,1); % nav->body
v_raw       = zeros(N,3);            % m/s (NED)
a_raw       = zeros(N,3);            % m/s^2 (NED)
omega_n     = zeros(N,3);            % rad/s (NED)

k = 1;
while ~isDone(traj)
    [llh_raw_deg(k,:), q_nb(k), v_raw(k,:), a_raw(k,:), omega_n(k,:)] = traj();
    k = k + 1;
end

llh_raw_deg = llh_raw_deg(1:N,:);
q_nb        = q_nb(1:N,:);
v_raw       = v_raw(1:N,:);
a_raw       = a_raw(1:N,:);
omega_n     = omega_n(1:N,:);

%% -------------------- LLH for INS: degrees -> radians --------------------
llh_raw_rad = llh_raw_deg;
llh_raw_rad(:,1:2) = deg2rad(llh_raw_rad(:,1:2));   % [rad rad m] (INS-ready)

%% -------------------- Euler angles for INS: [roll pitch yaw] rad --------
% quat2eul(...,'ZYX') returns [yaw pitch roll]
eul_ypr = quat2eul(q_nb,'ZYX');      % [psi theta phi]
eul     = eul_ypr(:,[3 2 1]);        % [phi theta psi] = [roll pitch yaw]

%% -------------------- Angular rate: nav -> body -------------------------
omega_ib_b = zeros(N,3);
for i = 1:N
    C_bn = rotmat(q_nb(i),'frame');           % nav -> body
    omega_ib_b(i,:) = (C_bn * omega_n(i,:).').';
end

%% -------------------- LLH(deg) -> NED position (for checks/filtering) ---
pos_ned_raw = zeros(N,3);
for i = 1:N
    p_ecef = trasf_geod2ecef(llh_raw_deg(i,:)); % <-- DEG input (as original)
    pos_ned_raw(i,:) = trasf_ecef2ned(p_ecef, origin_ECEF, origin_NED_lat, origin_NED_lon);
end

%% -------------------- Optional filtering --------------------------------
v_n = v_raw;
a_n = a_raw;
pos_ned = pos_ned_raw;

if use_filtered_acc
    fs = 1/ST;
    d  = fdesign.lowpass('N,Fc', order, fc, fs);
    firFilter = design(d, 'window', 'Window', @hamming);

    a_n = filtfilt(firFilter.Numerator, 1, a_raw);

    v_n = cumtrapz(t, a_n) + v_raw(1,:);
    pos_ned = cumtrapz(t, v_n) + pos_ned_raw(1,:);

    % Convert filtered NED -> ECEF -> LLH (likely returns DEG)
    llh_filt_deg = zeros(N,3);
    for i = 1:N
        p_ecef = trasf_ned2ecef(pos_ned(i,:), origin_ECEF, origin_NED_lat, origin_NED_lon);
        llh_filt_deg(i,:) = trasf_ecef2geod(p_ecef);   % <-- likely DEG output
    end

    % Convert to INS radians for output
    llh = llh_filt_deg;
    llh(:,1:2) = deg2rad(llh(:,1:2));
else
    llh = llh_raw_rad; % already INS-ready
end

%% -------------------- Specific force (body) -----------------------------
g_n = repmat([0 0 g0], N, 1);   % NED (+Down)
f_n = a_n - g_n;

f_ib_b = zeros(N,3);
for i = 1:N
    C_bn = rotmat(q_nb(i),'frame');           % nav -> body
    f_ib_b(i,:) = (C_bn * f_n(i,:).').';
end

%% -------------------- Save INS-ready trajectory -------------------------
trajData = struct();
trajData.t          = t;

trajData.llh        = llh;         % [rad rad m]
trajData.llh_raw    = llh_raw_rad; % [rad rad m]
trajData.v_n        = v_n;         % [m/s] NED
trajData.v_raw      = v_raw;
trajData.eul        = eul;         % [roll pitch yaw] rad
trajData.q_nb       = q_nb;

trajData.omega_ib_b = omega_ib_b;  % [rad/s] body
trajData.f_ib_b     = f_ib_b;      % [m/s^2] body

trajData.a_n = a_n; % m/s^2 (NED)

save(saveFile, "trajData");

%% -------------------- Sanity checks -------------------------------------
assert(max(abs(trajData.llh(:,1))) < pi,  'Latitude not in radians');
assert(max(abs(trajData.eul(:)))    < pi,  'Euler angles not in radians');

disp("Trajectory saved in INS-consistent format: llh [rad rad m], eul [roll pitch yaw] rad.");