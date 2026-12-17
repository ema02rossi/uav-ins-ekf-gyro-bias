% WP_gen;

%% options
AutoOrientation = 0;        % 0 to specify orientation in waypoints, 1 for auto-Orientation
use_filtered_acc = 1;       % using true (0) or filtered acceleration (1)

%% trajectory generation

% Generate trajectory in geodetic system using waypoints
if AutoOrientation == 1
    trajectory = geoTrajectory(waypoints_geod(:,2:4), ...
    'TimeOfArrival',waypoints_geod(:,1), 'AutoPitch', true, 'AutoBank', true,'SampleRate',1/ST);
else
    trajectory = geoTrajectory(waypoints_geod(:,2:4), ...
    TimeOfArrival = waypoints_geod(:,1), ...
    Orientation = quaternion(waypoints_geod(:,5:7),"eulerd","ZYX","frame"), ...
    SampleRate = 1/ST);
end

% waypointInfo returns a table of specified constraints.
tInfo = waypointInfo(trajectory);
t_end = tInfo.TimeOfArrival(end);


%% trajectory samples extraction
trajectory.reset();
time = 0:ST:(tInfo.TimeOfArrival(end)-ST);                                      % time vector
time=time'; 
quat = zeros(tInfo.TimeOfArrival(end)*trajectory.SampleRate,1,"quaternion");    % orientation quaternion
vel_n = zeros(tInfo.TimeOfArrival(end)*trajectory.SampleRate,3);                % velocity in navigation frame [m/s, m/s, m/s]
acc_n = zeros(tInfo.TimeOfArrival(end)*trajectory.SampleRate,3);                % acceleration in navigation frame [m/s^2, m/s^2, m/s^2]
pos_geod = zeros(tInfo.TimeOfArrival(end)*trajectory.SampleRate,3);             % position in geodetic system -> lat lon alt [deg, deg, m]
omega_n = zeros(tInfo.TimeOfArrival(end)*trajectory.SampleRate,3);              % angular rate -> x_axiz y_axis z_axis [rad/s, rad/s, rad/s]

count = 1;
while ~isDone(trajectory)
   [pos_geod(count,:),quat(count),vel_n(count,:),acc_n(count,:),omega_n(count,:)] = trajectory();
   count = count + 1;
end




%% create ideal inertial measurements

quat_c = compact(quat); % conversion from quaternion type to vector form
omega_b = omega_n;
acc = omega_n;

for idx=1:length(time)
    q_in = quat(idx,:);    
    rm = rotmat(q_in,'frame');                              % rotation matrix from navigation to body
    omega_b(idx,:) = (rm*omega_n(idx,:)')';                 % rotate omega to body frame
    eul_out = quat2eul(q_in,'ZYX'); 
    eul_out = eul_out([3 2 1]);                             % adjust order of angles returned by rotm2eul
    rpy(idx,:) = eul_out;                                   % euler angles (only to plot arrows)
    acc(idx,:) = navi2body(quat_c(idx,:),acc_n(idx,:));      
end



%% verify that acceleration and velocity are consistent with position

pos_init_ECEF = trasf_geod2ecef(pos_geod(1,:));                         % conversion from GEOD to ECEF of the initial position

pos_init_NED = trasf_ecef2ned(pos_init_ECEF,origin_ECEF,origin_NED_lat,origin_NED_lon);       % conversion from ECEF to NED of the initial position

% integrate navigation velocity 
pos_n_vi = cumsum(vel_n).* ST + pos_init_NED;
pos_n_ai = cumsum(cumsum(acc_n).* ST + vel_n(1,:)).* ST + pos_init_NED;

pos_n_vi_t = cumtrapz(vel_n).* ST + pos_init_NED;
pos_n_ai_t = cumtrapz(cumtrapz(acc_n).* ST + vel_n(1,:)).* ST + pos_init_NED;

pos_geod_vi = zeros(length(pos_n_vi),3); 
pos_geod_ai = zeros(length(pos_n_vi),3);
pos_geod_vi_t = zeros(length(pos_n_vi),3);
pos_geod_ai_t = zeros(length(pos_n_vi),3);

for i = 1 : length(pos_n_ai_t) 

    % Conversion from NED to ECEF
    pos_ecef_vi = trasf_ned2ecef(pos_n_vi(i,:), origin_ECEF, origin_NED_lat, origin_NED_lon);
    pos_ecef_ai = trasf_ned2ecef(pos_n_ai(i,:), origin_ECEF, origin_NED_lat, origin_NED_lon);
    pos_ecef_vi_t = trasf_ned2ecef(pos_n_vi_t(i,:), origin_ECEF, origin_NED_lat, origin_NED_lon);
    pos_ecef_ai_t = trasf_ned2ecef(pos_n_ai_t(i,:), origin_ECEF, origin_NED_lat, origin_NED_lon);
     
    % Conversion from ECEF to GEOD
    pos_geod_vi(i,:) = trasf_ecef2geod(pos_ecef_vi);
    pos_geod_ai(i,:) = trasf_ecef2geod(pos_ecef_ai);
    pos_geod_vi_t(i,:) = trasf_ecef2geod(pos_ecef_vi_t);
    pos_geod_ai_t(i,:) = trasf_ecef2geod(pos_ecef_ai_t);

end




%% verify that angular velocity is consistent with quaternion orientation             
                
% Calculate attitude variation in quaternion form
quat_i = quat_c;
for idx=2:length(time)
    d_angle = omega_b(idx,:) .* ST;
    d_quaternion = eul2quat([d_angle(3), d_angle(2), d_angle(1)]);
    quat_i(idx,:) = q_multi(quat_i(idx - 1,:), d_quaternion);
end

quat_crt = quat_c;
quat_i_conv = quat_i;
% for idxx=1:length(time)
%     k = quat_c(idxx,:);
%     quat_crt(idxx,:) = conv_quat(quat_c(idxx,:));
%     quat_i_conv(idxx,:) = conv_quat(quat_i(idxx,:));
% end

quat_err = quat_crt - quat_i_conv;


%% smooth accelerations and recompute everything

% signal filtering parameters
fs = 1/ST;
fc = 1;                           % cutoff frequency
order = 100;                      % filter order
% FIR design
d = fdesign.lowpass('N,Fc', order, fc, fs);
firFilter = design(d, 'window', 'Window', @hamming);
% Filter acceleration in navigation frame with a Non causal filter
acc_n_filt = filtfilt(firFilter.Numerator, 1, acc_n);



% recompute velocity and position (starting from 0 velocity)
vel_n_filt = cumtrapz(acc_n_filt).* ST + vel_n(1,:);
pos_n_filt = cumtrapz(vel_n_filt).* ST + pos_init_NED;

pos_geod_filt = zeros(length(pos_n_filt),3);
for i = 1 : length(pos_n_ai_t)
    
    pos_ecef_filt = trasf_ned2ecef(pos_n_filt(i,:), pos_init_ECEF, origin_NED_lat, origin_NED_lon);
    
    pos_geod_filt(i,:) = trasf_ecef2geod(pos_ecef_filt);

end


%recompute acc in body frame
acc_filt_b = acc;
for idx=1:length(time)
    q_in = quat_c(idx,:);
    acc_filt_b(idx,:) = navi2body(q_in,acc_n_filt(idx,:)); 
end



%% replace raw acc with filtered acc (and pos and vel)

if use_filtered_acc
    acc = acc_filt_b;  
    acc_n = acc_n_filt; 

    vel_n = vel_n_filt;

    pos_geod = pos_geod_filt;  
    pos_ned = pos_n_filt; 
end

% position with quiver

% Calculation of max and min values of coordinates in order to scale the axis
max_nord = max(pos_ned(:,1));
min_nord = min(pos_ned(:,1));
max_est = max(pos_ned(:,2));
min_est = min(pos_ned(:,2));
max_down = max(-pos_ned(:,3));
min_down = min(-pos_ned(:,3));

 % Axis scale
% nord_range = max_nord - min_nord;
% est_range = max_est - min_est;
% down_range = max_down - min_down;
% 
% quiver_scale_factor = min([nord_range, est_range, down_range])/max([nord_range, est_range, down_range])*10;
% scale_lat = 1; 
% scale_lon = 1; 
% scale_alt = 1;

