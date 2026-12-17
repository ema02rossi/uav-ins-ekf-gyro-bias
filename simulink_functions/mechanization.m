function [Theta_n, v_n, p_llh] = mechanization(f_ib_b, omega_ib_b, delta_Theta, delta_v_n, delta_p, par_NF)
%MECHANIZATION  Full strapdown mechanization (Euler 3-2-1, NED, LLA) + error injection.
%
% Inputs
%   f_ib_b      [3x1]  specific force in body (m/s^2), already bias-corrected
%   omega_ib_b  [3x1]  gyro body rates (rad/s)
%   delta_Theta [3x1]  EKF attitude error estimate (rad)  (your convention: additive error -> subtract)
%   delta_v_n   [3x1]  EKF velocity error estimate in NED (m/s) (subtract)
%   delta_p     [3x1]  EKF position error estimate in LLA [rad;rad;m] (subtract)
%   par_NF      struct with:
%                - par_NF.par_Earth.(r_e, omega_ie, f, epsilon, g_WGS_0, g_WGS_1)
%                - par_NF.T_IMU
%                - par_NF.Theta_n_0, par_NF.v_n_0, par_NF.p_llh_0
%
% Outputs
%   Theta_n     [3x1]  Euler [phi;theta;psi] (rad)
%   v_n         [3x1]  velocity NED (m/s)
%   p_llh       [3x1]  [lat;lon;h] (rad,rad,m)

% ---------------- Persistent nominal states ----------------
persistent Theta v p
if isempty(Theta)
    Theta = par_NF.Theta_n_0(:);
    v     = par_NF.v_n_0(:);
    p     = par_NF.p_llh_0(:);
end

% Required parameters (no fallbacks)
E  = par_NF.par_Earth;
dt = par_NF.T_IMU;

lat = p(1); lon = p(2); h = p(3);

% Earth radii + gravity
[RM, RN, e2] = radii_of_curvature(lat, E);
% g = gravity_somigliana(lat, h, E, e2);        % [m/s^2]
g    = 9.80665; % per ora provo a tenerli coerenti
g_n = [0; 0; g];                               % NED (+Down)

% Current attitude DCMs
Cbn = dcm_b_n_from_eul(Theta.'); if ndims(Cbn)==3, Cbn = Cbn(:,:,1); end
Cnb = Cbn.';

% Earth + transport rates in NED
omega_ie_n = [ E.omega_ie*cos(lat); 0; -E.omega_ie*sin(lat) ];                % [rad/s]
omega_en_n = [ v(2)/(RN+h); -v(1)/(RM+h); -v(2)*tan(lat)/(RN+h) ];            % [rad/s]
omega_in_n = omega_ie_n + omega_en_n;                                         % [rad/s]

% ---------------- 1) Attitude propagation (Euler, full rates) ------------
% omega_nb_b = omega_ib_b - omega_in_b, with omega_in_b = Cnb*omega_in_n
omega_nb_b = omega_ib_b(:) - (Cnb * omega_in_n);
Theta = Theta + eul_rate_matrix_321(Theta) * omega_nb_b * dt;
Theta(3) = wrapToPi_local(Theta(3));

% Update DCM after attitude propagation
Cbn = dcm_b_n_from_eul(Theta.'); if ndims(Cbn)==3, Cbn = Cbn(:,:,1); end

% ---------------- 2) Velocity propagation (NED, coriolis + transport) ----
f_n = Cbn * f_ib_b(:);
v   = v + ( f_n + g_n - cross( (2*omega_ie_n + omega_en_n), v ) ) * dt;

% ---------------- 3) Position propagation (LLA from NED velocity) --------
lat = p(1); h = p(3);
[RM, RN, ~] = radii_of_curvature(lat, E);
p(1) = p(1) + v(1)/(RM + h) * dt;                          % lat_dot
p(2) = p(2) + v(2)/((RN + h)*max(cos(lat),1e-9)) * dt;     % lon_dot
p(3) = p(3) - v(3) * dt;                                   % h_dot = -vD

% ---------------- 4) Error injection (your convention: subtract) --------
Theta = Theta - delta_Theta(:);
v     = v     - delta_v_n(:);
p     = p     - delta_p(:);
Theta(3) = wrapToPi_local(Theta(3));

% Outputs
Theta_n = Theta;
v_n     = v;
p_llh   = p;

end

% ======================= Helpers =======================

function T = eul_rate_matrix_321(Theta)
% 3-2-1 Euler rates: Theta_dot = T(Theta)*omega_nb_b
phi = Theta(1); th = Theta(2);
cph = cos(phi); sph = sin(phi);
cth = cos(th);  sth = sin(th);
cth = max(cth, 1e-9);
T = [1, sph*sth/cth,  cph*sth/cth;
     0, cph,         -sph;
     0, sph/cth,      cph/cth];
end

function [RM,RN,e2] = radii_of_curvature(lat, E)
a  = E.r_e; f = E.f; e2 = f*(2 - f);
s  = sin(lat); den = sqrt(1 - e2*s*s);
RN = a/den;
RM = a*(1 - e2)/(den^3);
end

function g = gravity_somigliana(lat, h, E, e2)
% Somigliana normal gravity + simple height correction
s2 = sin(lat)^2;
gamma = E.g_WGS_0*(1 + E.g_WGS_1*s2)/sqrt(1 - e2*s2);  % [m/s^2]
g = gamma * (1 - 2*h/E.r_e);                           % simple altitude correction
end

function ang = wrapToPi_local(ang)
ang = mod(ang + pi, 2*pi) - pi;
end