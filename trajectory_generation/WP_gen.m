%% Script Matlab for the trjectory generation 
%  It provides the waypoints for the trajectory_generation_from_wp_geod.m script

clc, clear all, close all
format long

traj_sel = 1;  % select '1' or '2'or '3'

ST = 1/200; % Sample time


%% WGS-84 parameter

global re rp e2 ep2

re = 6378137; % Semimajor axis [m]
rp = 6356752.314245; % Semiminor axis [m]
e2 = 0.00669437999013; % Squared eccentricity
ep2 = (re^2 - rp^2) / rp^2; % Second order eccentricity
f = 298.257223563; % flattening
m = 3.44*10^(-3); 
g_w0 = 9.7803267714; % gravity at equator [m/s^2]
g_w1 = 0.00193185138639; % gravity formula costant
W_IE_I = 7.292115 *10^-5;  % ECEF absolute angular velocity in ECI [rad/s]


%% NED origin in GEOD coordinates(lat, lon, alt) = [°,°,m]

origin_NED_lat = 42; % [°] Nord
origin_NED_lon = 10;  % [°] Est
origin_NED_alt = 20;  % altitude [m]
origin_NED = [origin_NED_lat; origin_NED_lon; origin_NED_alt];

origin_ECEF = trasf_geod2ecef(origin_NED); % NED origin in ECEF coordinates


%% First trajectory

if traj_sel==1 

    t_max = 200; % Simulation time
    time = (0:ST:(t_max))'; % time vector

    % Preallocate NED vectors
    pos_NED_N = zeros(length(time),1);
    pos_NED_E = zeros(length(time),1);
    pos_NED_D = zeros(length(time),1);
    yaw = zeros(length(time),1);
    pitch = zeros(length(time),1);
    roll = zeros(length(time),1);

    % Trajectory phases
    t1_end = 30;   % Takeoff and climb
    t2_end = 70;   % Turn
    t3_end = 130;  % Straight cruise
    t4_end = 170;  % Turn and descend
    t5_end = t_max; % Final approach

    % Parameters
    v_climb = 10;         % m/s horizontal speed during climb
    climb_rate = -2;      % m/s (negative down = climbing)
    turn_radius = 100;    % meters
    v_cruise = 20;        % m/s cruise speed
    desc_rate = 1.5;      % m/s descent rate (positive down)
    angle_rate = v_cruise / turn_radius; % rad/s for constant turn

    % Initialize
    n = 0; e = 0; d = 0;
    heading = 0;
    v_init_NED = [v_climb 0 climb_rate];
    
    for i = 1:length(time)
        t = time(i);
        if t <= t1_end
            % Phase 1: Takeoff and climb straight
            pos_NED_N(i) = n + v_climb * t;
            pos_NED_E(i) = e;
            pos_NED_D(i) = d + climb_rate * t;
            yaw(i) = 0;
            pitch(i) = atan2(-climb_rate, v_climb); % pitch based on climb angle
        elseif t <= t2_end
            % Phase 2: Turn at constant radius
            dt = t - t1_end;
            theta = angle_rate * dt;
            pos_NED_N(i) = pos_NED_N(t1_end/ST+1) + turn_radius * sin(theta);
            pos_NED_E(i) = pos_NED_E(t1_end/ST+1) + turn_radius * (1 - cos(theta));
            pos_NED_D(i) = pos_NED_D(t1_end/ST+1);
            yaw(i) = theta;
            pitch(i) = 0;
            roll(i) = 0.3;
        elseif t <= t3_end
            % Phase 3: Straight cruise
            dt = t - t2_end;
            heading = angle_rate * (t2_end - t1_end); % constant from end of turn
            pos_NED_N(i) = pos_NED_N(t2_end/ST+1) + v_cruise * dt * cos(heading);
            pos_NED_E(i) = pos_NED_E(t2_end/ST+1) + v_cruise * dt * sin(heading);
            pos_NED_D(i) = pos_NED_D(t2_end/ST+1);
            yaw(i) = heading;
            pitch(i) = 0;
        elseif t <= t4_end
            % Phase 4: Turn and descend
            dt = t - t3_end;
            theta = angle_rate * dt;
            pos_NED_N(i) = pos_NED_N(t3_end/ST+1) + turn_radius * (cos(0) - cos(theta));
            pos_NED_E(i) = pos_NED_E(t3_end/ST+1) + turn_radius * sin(theta);
            pos_NED_D(i) = pos_NED_D(t3_end/ST+1) + desc_rate * dt;
            yaw(i) = pi + theta;
            pitch(i) = atan2(desc_rate, v_cruise);
            roll(i) = -0.3;
        else
            % Phase 5: Final straight approach
            dt = t - t4_end;
            pos_NED_N(i) = pos_NED_N(t4_end/ST+1) + v_climb * dt;
            pos_NED_E(i) = pos_NED_E(t4_end/ST+1);
            pos_NED_D(i) = pos_NED_D(t4_end/ST+1) + desc_rate * dt;
            yaw(i) = pi;
            pitch(i) = atan2(desc_rate, v_climb);
        end
    end

    pos_ned = [pos_NED_N pos_NED_E pos_NED_D];

    euler_angles = [yaw, pitch, roll];

    total_trajectory = [pos_ned, euler_angles];
    
   
    %% Conversion of the trajectory from NED to ECEF and from ECEF to GEOD
    
    for i = 1 : length(pos_ned)
    
        %  NED to ECEF 
        pos_ecef = trasf_ned2ecef(pos_ned(i,:), origin_ECEF, origin_NED_lat, origin_NED_lon);
        
        % ECEF to GEOD
        pos_lla(i,:) = trasf_ecef2geod(pos_ecef);
        
    end

    %% Calculation of vel and acc
    

    % Velocities calculation
    vel_NED_N = [0; diff(pos_NED_N)/ST];
    vel_NED_E = [0; diff(pos_NED_E)/ST];
    vel_NED_D = [0; diff(pos_NED_D)/ST];
    vel_NED =   [vel_NED_N vel_NED_E vel_NED_D];
    
    % acceleration calculation
    acc_NED_N = [0; diff(vel_NED_N)/ST];
    acc_NED_E = [0; diff(vel_NED_E)/ST];
    acc_NED_D = [0; diff(vel_NED_D)/ST];
    acc_NED = [acc_NED_N acc_NED_E acc_NED_D];
    
    
    %% Calculation of orientation in Euler angles (ZYX) and conversion in quaternion
    
    psi_wp = zeros(length(vel_NED_D),1); 
    theta_wp = zeros(length(vel_NED_D),1);
    phi_wp = zeros(length(vel_NED_D),1);
    
    g = 9.81;  % gravitational acceleration [m/s^2]
    
    for i = 1 : length(vel_NED_D)
        psi_wp(i) = unwrap(atan2(vel_NED_E(i,1), vel_NED_N(i,1)));    
        theta_wp(i) = unwrap(atan2(-vel_NED_D(i,1), sqrt(vel_NED_N(i,1)^2 + vel_NED_E(i,1)^2))); 
        phi_wp(i) = unwrap(atan2(acc_NED_E(i,1), acc_NED_D(i,1) + g));
    end
    
    % Conversion of angles from radians to degrees
    euler_angles = rad2deg([psi_wp theta_wp phi_wp]);               % [yaw, pitch, roll]
    quat_wp = eul2quat([psi_wp theta_wp phi_wp],'ZYX');             % orientation quaternion

    
    %% Waypoints generation

    % Come waypoints prendiamo 45 punti della traiettoria, equidistanziati
    % nel tempo
    num_waypoints = 45;
    ind = round(linspace(1, length(time), num_waypoints));

    % wp: Time [s], Position (x,y,z) [m], Orientation (yaw pitch roll) [DEG]
    waypoints_ned = [time(ind), total_trajectory(ind, :)];
    waypoints_geod = [time(ind), pos_lla(ind, :), euler_angles(ind, :)];

    waypoints_geod = [waypoints_geod(1,:);
                      0.5 waypoints_geod(1,2:7);
                      waypoints_geod(2:num_waypoints,:)];  % in order to have v(0)=0 and a(0)=0



%% Second trajectory

elseif traj_sel==2

    waypoints_ned = [ 0   0   0         0         0         0         0;...        
        1   0           0         0         0         0         0;...
    6.9444   27.0353  -11.0895    -1.2691  -17.8689    4.6448    4.4314;...
   13.8889   38.0952  -25.0973    -2.4873  -51.7070   -1.8029   -1.8645;...
   20.8333   46.6974  -48.0545    -3.6128  -69.4588   -6.6726   -6.1263;...
   27.7778   39.6313  -71.0117    -4.7212 -107.1080  -10.8735   -9.1531;...
   34.7222   27.9570  -79.9611    -5.9627 -142.5267  -13.1720   -8.7144;...
   41.6667  -44.5469  -82.2957    -6.4027 -178.1557   -8.0442   -2.0766;...
   48.6111  -67.5883  -74.9027    -7.0973  162.2108   -6.5044    3.2926;...
   55.5556  -81.7204  -50.3891    -8.6248  119.9635   -8.1054    3.0096;...
   62.5000  -86.3287   -3.3074   -10.7885   95.5902   -7.6819   -1.3601;...
   69.4444  -85.4071   47.2763   -13.3720   88.9562   -3.7470   -6.6140;...
   76.3889  -69.7389   76.4591   -15.2714   61.7688    1.5208  -12.3492;...
   83.3333  -46.3902   86.9650   -15.9091   24.2255    9.3477  -13.2543;...
   90.2778  -19.3548   89.2996   -15.7643    4.9355   14.8030   -8.1259;...
   97.2222    2.1505   88.9105   -14.7595   -1.0366   14.6919   -6.5567;...
  104.1667    8.6022   88.9105   -13.5347         0   11.9302   -7.4452;...
  111.1111   12.2888   86.9650   -13.3567  -27.8217    3.0853   -7.7571;...
  118.0556   14.1321   85.4086   -13.6538  -40.1763   -8.4237   -8.6308;...
  125.0000   15.0538   83.0739   -13.8232  -68.4570  -13.3703   -4.1111;...
  131.9444   14.1321   78.7938   -14.4416 -102.1521  -12.4273    4.4139;...
  138.8889    7.6805   78.4047   -14.8874 -176.5486   -8.7867    9.2389;...
  145.8333   -0.9217   76.4591   -14.2209 -167.2560   -0.4272    9.7053;...
  152.7778   -1.5361   70.2335   -13.3239  -95.6365    5.8486    6.1606;...
  159.7222    0.3072   64.3969   -12.2226  -72.4727    6.2868   -0.1808;...
  166.6667    6.7588   62.4514   -11.1399  -16.7810    8.5828   -0.7664;...
  173.6111   11.0599   60.1167   -10.8808  -28.4932   12.3066    4.7437;...
  180.5556   15.9754   55.4475   -10.5200  -43.5283   12.0021    8.3825;...
  187.5000   16.8971   49.2218    -9.3512  -81.5790    6.3497    7.3499;...
  194.4444   15.0538   42.6070    -7.4707 -105.5714   -0.8404    1.7566;...
  201.3889   14.1321   35.2140    -5.0758  -97.1062   -6.5643   -2.5193;...
  208.3333   11.0599   29.3774    -2.7465 -117.7610   -9.9435   -0.2147;...
  215.2778    8.6022   25.8755    -1.8824 -125.0622  -11.0863    2.4769;...
  222.2222    6.7588   20.8171    -2.2549 -110.0222  -11.5590    4.6307;...
  229.1667    2.1505   11.8677    -1.6681 -117.2452   -8.1527    5.6081;...
  236.1111    0.3072    5.6420    -0.5689 -106.4931   -2.8508    3.2170;...
  243.0556    0.3072    4.8638   -0.9765  -90.0000    4.6519   -1.9190;...
  250.0000   -0.6144    1.7510    0.000   -106.4931   14.8082   -9.5876];
  

    pos_lla = zeros(length(waypoints_ned(:,1)),3);

    for i = 1 : length(waypoints_ned(:,1))
        pos_ecef = trasf_ned2ecef(waypoints_ned(i,2:4), origin_ECEF, origin_NED_lat, origin_NED_lon);
        pos_lla(i,:) = trasf_ecef2geod(pos_ecef);
    end

    waypoints_geod = [waypoints_ned(:,1), pos_lla, waypoints_ned(:,5:7)];

%% Third trajectory = traj_sel==2 + 50s standstill at start
elseif traj_sel==3

    % --- your usual waypoints (same as traj_sel==2) ---
    wp2 = [ 0   0   0         0         0         0         0;...
        1   0           0         0         0         0         0;...
        6.9444   27.0353  -11.0895    -1.2691  -17.8689    4.6448    4.4314;...
        13.8889   38.0952  -25.0973    -2.4873  -51.7070   -1.8029   -1.8645;...
        20.8333   46.6974  -48.0545    -3.6128  -69.4588   -6.6726   -6.1263;...
        27.7778   39.6313  -71.0117    -4.7212 -107.1080  -10.8735   -9.1531;...
        34.7222   27.9570  -79.9611    -5.9627 -142.5267  -13.1720   -8.7144;...
        41.6667  -44.5469  -82.2957    -6.4027 -178.1557   -8.0442   -2.0766;...
        48.6111  -67.5883  -74.9027    -7.0973  162.2108   -6.5044    3.2926;...
        55.5556  -81.7204  -50.3891    -8.6248  119.9635   -8.1054    3.0096;...
        62.5000  -86.3287   -3.3074   -10.7885   95.5902   -7.6819   -1.3601;...
        69.4444  -85.4071   47.2763   -13.3720   88.9562   -3.7470   -6.6140;...
        76.3889  -69.7389   76.4591   -15.2714   61.7688    1.5208  -12.3492;...
        83.3333  -46.3902   86.9650   -15.9091   24.2255    9.3477  -13.2543;...
        90.2778  -19.3548   89.2996   -15.7643    4.9355   14.8030   -8.1259;...
        97.2222    2.1505   88.9105   -14.7595   -1.0366   14.6919   -6.5567;...
        104.1667    8.6022   88.9105   -13.5347         0   11.9302   -7.4452;...
        111.1111   12.2888   86.9650   -13.3567  -27.8217    3.0853   -7.7571;...
        118.0556   14.1321   85.4086   -13.6538  -40.1763   -8.4237   -8.6308;...
        125.0000   15.0538   83.0739   -13.8232  -68.4570  -13.3703   -4.1111;...
        131.9444   14.1321   78.7938   -14.4416 -102.1521  -12.4273    4.4139;...
        138.8889    7.6805   78.4047   -14.8874 -176.5486   -8.7867    9.2389;...
        145.8333   -0.9217   76.4591   -14.2209 -167.2560   -0.4272    9.7053;...
        152.7778   -1.5361   70.2335   -13.3239  -95.6365    5.8486    6.1606;...
        159.7222    0.3072   64.3969   -12.2226  -72.4727    6.2868   -0.1808;...
        166.6667    6.7588   62.4514   -11.1399  -16.7810    8.5828   -0.7664;...
        173.6111   11.0599   60.1167   -10.8808  -28.4932   12.3066    4.7437;...
        180.5556   15.9754   55.4475   -10.5200  -43.5283   12.0021    8.3825;...
        187.5000   16.8971   49.2218    -9.3512  -81.5790    6.3497    7.3499;...
        194.4444   15.0538   42.6070    -7.4707 -105.5714   -0.8404    1.7566;...
        201.3889   14.1321   35.2140    -5.0758  -97.1062   -6.5643   -2.5193;...
        208.3333   11.0599   29.3774    -2.7465 -117.7610   -9.9435   -0.2147;...
        215.2778    8.6022   25.8755    -1.8824 -125.0622  -11.0863    2.4769;...
        222.2222    6.7588   20.8171    -2.2549 -110.0222  -11.5590    4.6307;...
        229.1667    2.1505   11.8677    -1.6681 -117.2452   -8.1527    5.6081;...
        236.1111    0.3072    5.6420    -0.5689 -106.4931   -2.8508    3.2170;...
        243.0556    0.3072    4.8638   -0.9765  -90.0000    4.6519   -1.9190;...
        250.0000   -0.6144    1.7510    0.000   -106.4931   14.8082   -9.5876];

    T_still = 50;   % [s] standstill duration
    yaw0   = wp2(1,5);
    pitch0 = wp2(1,6);
    roll0  = wp2(1,7);

    % standstill waypoints: t=0 and t=50 at same pose
    wp_still = [ 0        wp2(1,2:4)   yaw0 pitch0 roll0;
                 T_still  wp2(1,2:4)   yaw0 pitch0 roll0 ];

    % shift original motion in time by +50s
    wp2_shift = wp2;
    wp2_shift(:,1) = wp2_shift(:,1) + T_still;

    % concatenate (avoid duplicating the first point of wp2)
    waypoints_ned = [wp_still; wp2_shift(2:end,:)];

    % compute GEOD waypoints as usual
    pos_lla = zeros(length(waypoints_ned(:,1)),3);
    for i = 1:length(waypoints_ned(:,1))
        pos_ecef = trasf_ned2ecef(waypoints_ned(i,2:4), origin_ECEF, origin_NED_lat, origin_NED_lon);
        pos_lla(i,:) = trasf_ecef2geod(pos_ecef);
    end
    waypoints_geod = [waypoints_ned(:,1), pos_lla, waypoints_ned(:,5:7)];

else
    error('traj_sel must be 1, 2, or 3.');
end
