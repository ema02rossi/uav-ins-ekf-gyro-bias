%% ===================================================================== %%
%  RUN THIS FILE IN ORDER TO PLOT THE RESULTS
%% ===================================================================== %%

% --- LaTeX rendering ---
set(groot, 'defaultTextInterpreter', 'latex');
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');

% ---------- export config ----------
ts_str = datestr(now,'yyyymmdd_HHMMSS');
export_dir = fullfile(pwd, 'risultati');

if ~exist(export_dir,'dir')
    mkdir(export_dir);
end

% ======================================================================
% Extract mandatory signals
% ======================================================================

[t, Theta_n_true] = tsNx3FromSim(sim_out, 'Theta_n_true', true);
[~, v_n_true]     = tsNx3FromSim(sim_out, 'v_n_true',     true);
[~, p_llh_true]   = tsNx3FromSim(sim_out, 'p_llh_true',   true);

[~, Theta_n]      = tsNx3FromSim(sim_out, 'Theta_n',      true);
[~, v_n]          = tsNx3FromSim(sim_out, 'v_n',          true);
[~, p_llh]        = tsNx3FromSim(sim_out, 'p_llh',        true);

% ---------- mechanization-only / comparison branch ----------
[~, Theta_n_MEC]  = tsNx3FromSim(sim_out, 'Theta_n_MEC',  true);
[~, v_n_MEC]      = tsNx3FromSim(sim_out, 'v_n_MEC',      true);
[~, p_llh_MEC]    = tsNx3FromSim(sim_out, 'p_llh_MEC',    true);

% ---------- EKF internal logs ----------
[~, delta_Theta]    = tsNx3FromSim(sim_out, 'delta_Theta',    true);
[~, delta_v_n]      = tsNx3FromSim(sim_out, 'delta_v_n',      true);
[~, delta_p]        = tsNx3FromSim(sim_out, 'delta_p',        true);
[~, bias_gyro]       = tsNx3FromSim(sim_out, 'bias_gyro',       true);
[~, omega_ib_b_detrend] = tsNx3FromSim(sim_out, 'omega_ib_b_detrend', true);

% ---------- EKF covariance trace, optional ----------
[t_Pk, tr_Pk] = tsTraceMatrixFromSim(sim_out, 'Pk', false);

% ======================================================================
% Extract optional GPS/MAG signals if logged
% ======================================================================

[t_GPS_llh, p_llh_GPS] = tsNx3FromSim(sim_out, 'p_llh_GPS', false);
[t_GPS_v,   v_n_GPS]   = tsNx3FromSim(sim_out, 'v_n_GPS',   false);
[t_MAG,     m_b_MAG]   = tsNx3FromSim(sim_out, 'm_b_MAG',   false);

% Some Simulink models may use different names. Try common alternatives.
if isempty(p_llh_GPS)
    [t_GPS_llh, p_llh_GPS] = tsNx3FromSim(sim_out, 'GPS_llh', false);
end

if isempty(v_n_GPS)
    [t_GPS_v, v_n_GPS] = tsNx3FromSim(sim_out, 'GPS_v_n', false);
end

if isempty(m_b_MAG)
    [t_MAG, m_b_MAG] = tsNx3FromSim(sim_out, 'mag_b', false);
end

% ======================================================================
% Errors
% ======================================================================

dTheta_est = wrapToPiLocal(Theta_n - Theta_n_true);
dv_est     = v_n - v_n_true;
dp_est     = p_llh - p_llh_true;

dTheta_mec = wrapToPiLocal(Theta_n_MEC - Theta_n_true);
dv_mec     = v_n_MEC - v_n_true;
dp_mec     = p_llh_MEC - p_llh_true;

% Convert LLH errors to local meters
dp_est_m = llhErrorToMeters(dp_est, p_llh_true, par_Earth);
dp_mec_m = llhErrorToMeters(dp_mec, p_llh_true, par_Earth);

% Optional GPS measurement errors
if ~isempty(p_llh_GPS)
    p_llh_true_at_GPS = interp1(t, p_llh_true, t_GPS_llh, 'linear', 'extrap');
    dp_GPS = p_llh_GPS - p_llh_true_at_GPS;
    dp_GPS(:,2) = wrapToPiLocal(dp_GPS(:,2));
    dp_GPS_m = llhErrorToMeters(dp_GPS, p_llh_true_at_GPS, par_Earth);
else
    dp_GPS_m = [];
end

if ~isempty(v_n_GPS)
    v_n_true_at_GPS = interp1(t, v_n_true, t_GPS_v, 'linear', 'extrap');
    dv_GPS = v_n_GPS - v_n_true_at_GPS;
else
    dv_GPS = [];
end

% ======================================================================
% Labels + units
% ======================================================================

lab_att  = {'$\phi$','$\theta$','$\psi$'};
lab_datt = {'$\delta\phi$','$\delta\theta$','$\delta\psi$'};

lab_v  = {'$v_N$','$v_E$','$v_D$'};
lab_dv = {'$\delta v_N$','$\delta v_E$','$\delta v_D$'};

lab_mag = {'$m_x^b$','$m_y^b$','$m_z^b$'};

units_att = '[rad]';
units_v   = '[m/s]';

% ======================================================================
% PLOTS
% ======================================================================

disp('Plotting...');

% ----------------------------------------------------------------------
% Attitude: TRUE vs EST
% ----------------------------------------------------------------------
figure('Name','Theta_n true vs est','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, Theta_n_true(:,i), t, Theta_n(:,i));
    grid on;
    ylabel([lab_att{i} ' ' units_att]);
    legend({'true','est'});
end

xlabel('t [s]');
sgtitle('Theta\_n: true vs est');

% ----------------------------------------------------------------------
% Attitude error
% ----------------------------------------------------------------------
figure('Name','Theta_n error est minus true','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, dTheta_est(:,i));
    grid on;
    ylabel([lab_datt{i} ' ' units_att]);
end

xlabel('t [s]');
sgtitle('Theta\_n error: est - true');

% ----------------------------------------------------------------------
% Attitude: MEC vs TRUE
% ----------------------------------------------------------------------
figure('Name','Theta_n_MEC mech vs true','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, Theta_n_true(:,i), t, Theta_n_MEC(:,i));
    grid on;
    ylabel([lab_att{i} ' ' units_att]);
    legend({'true','MEC'});
end

xlabel('t [s]');
sgtitle('Theta\_{n,MEC}: mech vs true');

% ----------------------------------------------------------------------
% Attitude MEC error
% ----------------------------------------------------------------------
figure('Name','Theta_n_MEC error MEC minus true','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, dTheta_mec(:,i));
    grid on;
    ylabel([lab_datt{i} ' ' units_att]);
end

xlabel('t [s]');
sgtitle('Theta\_{n,MEC} error: MEC - true');

% ----------------------------------------------------------------------
% Velocity: TRUE vs EST
% ----------------------------------------------------------------------
figure('Name','v_n true vs est','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, v_n_true(:,i), t, v_n(:,i));
    grid on;
    ylabel([lab_v{i} ' ' units_v]);
    legend({'true','est'});
end

xlabel('t [s]');
sgtitle('v\_n: true vs est');

% ----------------------------------------------------------------------
% Velocity error
% ----------------------------------------------------------------------
figure('Name','v_n error est minus true','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, dv_est(:,i));
    grid on;
    ylabel([lab_dv{i} ' ' units_v]);
end

xlabel('t [s]');
sgtitle('v\_n error: est - true');

% ----------------------------------------------------------------------
% Velocity: MEC vs TRUE
% ----------------------------------------------------------------------
figure('Name','v_n_MEC mech vs true','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, v_n_true(:,i), t, v_n_MEC(:,i));
    grid on;
    ylabel([lab_v{i} ' ' units_v]);
    legend({'true','MEC'});
end

xlabel('t [s]');
sgtitle('v\_{n,MEC}: mech vs true');

% ----------------------------------------------------------------------
% Velocity MEC error
% ----------------------------------------------------------------------
figure('Name','v_n_MEC error MEC minus true','Color','w');

for i = 1:3
    subplot(3,1,i);
    plot(t, dv_mec(:,i));
    grid on;
    ylabel([lab_dv{i} ' ' units_v]);
end

xlabel('t [s]');
sgtitle('v\_{n,MEC} error: MEC - true');

% ----------------------------------------------------------------------
% GPS velocity measurement if available
% ----------------------------------------------------------------------
if ~isempty(v_n_GPS)

    figure('Name','GPS velocity measurement vs true','Color','w');

    for i = 1:3
        subplot(3,1,i);
        plot(t, v_n_true(:,i), t_GPS_v, v_n_GPS(:,i), '.');
        grid on;
        ylabel([lab_v{i} ' ' units_v]);
        legend({'true','GPS'});
    end

    xlabel('t [s]');
    sgtitle('GPS velocity measurement vs true');

    figure('Name','GPS velocity measurement error','Color','w');

    for i = 1:3
        subplot(3,1,i);
        plot(t_GPS_v, dv_GPS(:,i), '.');
        grid on;
        ylabel([lab_dv{i} ' ' units_v]);
    end

    xlabel('t [s]');
    sgtitle('GPS velocity measurement error: GPS - true');
end

% ----------------------------------------------------------------------
% Position LLH: TRUE vs EST
% ----------------------------------------------------------------------
figure('Name','p_llh true vs est raw','Color','w');

subplot(3,1,1);
plot(t, p_llh_true(:,1), t, p_llh(:,1));
grid on;
ylabel('$\mathrm{lat}$ [rad]');
legend({'true','est'});

subplot(3,1,2);
plot(t, p_llh_true(:,2), t, p_llh(:,2));
grid on;
ylabel('$\mathrm{lon}$ [rad]');
legend({'true','est'});

subplot(3,1,3);
plot(t, p_llh_true(:,3), t, p_llh(:,3));
grid on;
ylabel('$h$ [m]');
xlabel('t [s]');
legend({'true','est'});

sgtitle('p\_{llh}: true vs est');

% ----------------------------------------------------------------------
% Position error in meters
% ----------------------------------------------------------------------
figure('Name','p_NED error est minus true meters','Color','w');

subplot(3,1,1);
plot(t, dp_est_m(:,1));
grid on;
ylabel('$\delta N$ [m]');

subplot(3,1,2);
plot(t, dp_est_m(:,2));
grid on;
ylabel('$\delta E$ [m]');

subplot(3,1,3);
plot(t, dp_est_m(:,3));
grid on;
ylabel('$\delta h$ [m]');
xlabel('t [s]');

sgtitle('p\_{llh} error: est - true');

% ----------------------------------------------------------------------
% Position LLH: MEC vs TRUE
% ----------------------------------------------------------------------
figure('Name','p_llh_MEC mech vs true raw','Color','w');

subplot(3,1,1);
plot(t, p_llh_true(:,1), t, p_llh_MEC(:,1));
grid on;
ylabel('$\mathrm{lat}$ [rad]');
legend({'true','MEC'});

subplot(3,1,2);
plot(t, p_llh_true(:,2), t, p_llh_MEC(:,2));
grid on;
ylabel('$\mathrm{lon}$ [rad]');
legend({'true','MEC'});

subplot(3,1,3);
plot(t, p_llh_true(:,3), t, p_llh_MEC(:,3));
grid on;
ylabel('$h$ [m]');
xlabel('t [s]');
legend({'true','MEC'});

sgtitle('p\_{llh,MEC}: mech vs true');

% ----------------------------------------------------------------------
% Position LLH MEC error
% ----------------------------------------------------------------------
figure('Name','p_llh_MEC error MEC minus true meters','Color','w');

subplot(3,1,1);
plot(t, dp_mec_m(:,1));
grid on;
ylabel('$\delta N$ [m]');

subplot(3,1,2);
plot(t, dp_mec_m(:,2));
grid on;
ylabel('$\delta E$ [m]');

subplot(3,1,3);
plot(t, dp_mec_m(:,3));
grid on;
ylabel('$\delta h$ [m]');
xlabel('t [s]');

sgtitle('p\_{llh,MEC} error: MEC - true');

% ----------------------------------------------------------------------
% GPS position measurement if available
% ----------------------------------------------------------------------
if ~isempty(p_llh_GPS)

    figure('Name','GPS LLH position measurement vs true raw','Color','w');

    subplot(3,1,1);
    plot(t, p_llh_true(:,1), t_GPS_llh, p_llh_GPS(:,1), '.');
    grid on;
    ylabel('$\mathrm{lat}$ [rad]');
    legend({'true','GPS'});

    subplot(3,1,2);
    plot(t, p_llh_true(:,2), t_GPS_llh, p_llh_GPS(:,2), '.');
    grid on;
    ylabel('$\mathrm{lon}$ [rad]');
    legend({'true','GPS'});

    subplot(3,1,3);
    plot(t, p_llh_true(:,3), t_GPS_llh, p_llh_GPS(:,3), '.');
    grid on;
    ylabel('$h$ [m]');
    xlabel('t [s]');
    legend({'true','GPS'});

    sgtitle('GPS LLH position measurement vs true');

    figure('Name','GPS LLH position measurement error meters','Color','w');

    subplot(3,1,1);
    plot(t_GPS_llh, dp_GPS_m(:,1), '.');
    grid on;
    ylabel('$\delta N$ [m]');

    subplot(3,1,2);
    plot(t_GPS_llh, dp_GPS_m(:,2), '.');
    grid on;
    ylabel('$\delta E$ [m]');

    subplot(3,1,3);
    plot(t_GPS_llh, dp_GPS_m(:,3), '.');
    grid on;
    ylabel('$\delta h$ [m]');
    xlabel('t [s]');

    sgtitle('GPS LLH position measurement error: GPS - true');
end

% ----------------------------------------------------------------------
% EKF outputs
% ----------------------------------------------------------------------
figure('Name','EKF outputs deltaTheta deltav deltap','Color','w');

subplot(3,1,1);
plot(t, delta_Theta);
grid on;
ylabel('$\delta\Theta$ [rad]');
legend({'x','y','z'});

subplot(3,1,2);
plot(t, delta_v_n);
grid on;
ylabel('$\delta v_n$ [m/s]');
legend({'N','E','D'});

subplot(3,1,3);
plot(t, delta_p);
grid on;
ylabel('$\delta p$ [rad, rad, m]');
xlabel('t [s]');
legend({'lat','lon','h'});

sgtitle('EKF outputs: $\delta\Theta$, $\delta v_n$, $\delta p$');

% ----------------------------------------------------------------------
% Accelerometer bias
% ----------------------------------------------------------------------
figure('Name','Accelerometer bias estimate vs true','Color','w');

plot(t, bias_gyro, 'LineWidth', 1.0);
grid on;
hold on;

if exist('bias_gyro_true','var')
    yline(bias_gyro_true(1), '--', '$b_{g,x}^{true}$', 'Interpreter','latex');
    yline(bias_gyro_true(2), '--', '$b_{g,y}^{true}$', 'Interpreter','latex');
    yline(bias_gyro_true(3), '--', '$b_{g,z}^{true}$', 'Interpreter','latex');
end

xlabel('t [s]');
ylabel('$b_g$ [m/s$^2$]');
legend({'$b_{g,x}$','$b_{g,y}$','$b_{g,z}$'});
sgtitle('Gyroscope bias: estimate vs true');

% ----------------------------------------------------------------------
% Detrended specific force
% ----------------------------------------------------------------------
figure('Name','f_ib_b detrended','Color','w');

plot(t, omega_ib_b_detrend);
grid on;
xlabel('t [s]');
ylabel('$f_{ib}^b$ [m/s$^2$]');
legend({'x','y','z'});
sgtitle('$f_{ib}^b$ detrended');

% ----------------------------------------------------------------------
% Magnetometer measurement if available
% ----------------------------------------------------------------------
if ~isempty(m_b_MAG)

    figure('Name','Magnetometer measurement body','Color','w');

    for i = 1:3
        subplot(3,1,i);
        plot(t_MAG, m_b_MAG(:,i));
        grid on;
        ylabel([lab_mag{i} ' [T]']);
    end

    xlabel('t [s]');
    sgtitle('Magnetometer measurement in BODY frame');
end

% ----------------------------------------------------------------------
% EKF covariance trace if available
% ----------------------------------------------------------------------
if ~isempty(tr_Pk)

    figure('Name','EKF covariance trace Pk','Color','w');

    plot(t_Pk, tr_Pk, 'LineWidth', 1.0);
    grid on;
    xlabel('t [s]');
    ylabel('$\mathrm{tr}(P_k)$');
    sgtitle('EKF covariance trace: $\mathrm{tr}(P_k)$');
end

% ----------------------------------------------------------------------
% 3D trajectory
% ----------------------------------------------------------------------
figure('Name','Trajectory raw lon lat h','Color','w');

plot3(p_llh_true(:,2), p_llh_true(:,1), p_llh_true(:,3), ...
      p_llh(:,2),      p_llh(:,1),      p_llh(:,3));

grid on;
xlabel('$\mathrm{lon}$ [rad]');
ylabel('$\mathrm{lat}$ [rad]');
zlabel('$h$ [m]');
legend({'true','est'});
view(3);
sgtitle('Trajectory: raw lon-lat-h');

disp('Plotting finished.');

% ======================================================================
% Export all figures as SVG
% ======================================================================

disp('Exporting figures...');

figs = findall(0,'Type','figure');

% Export in creation order
[~, idx] = sort([figs.Number]);
figs = figs(idx);

for k = 1:numel(figs)
    hfig = figs(k);

    nm = get(hfig,'Name');
    if isempty(nm)
        nm = sprintf('Figure_%d', hfig.Number);
    end

    base = regexprep(nm, '[^a-zA-Z0-9]+', '_');
    base = regexprep(base, '_+', '_');
    base = regexprep(base, '^_|_$', '');

    fname = sprintf('%02d_%s.svg', k, base);

    exportgraphics(hfig, fullfile(export_dir, fname), 'ContentType','image');
end

disp(['Plots exported to: ' export_dir]);

%% ===================================================================== %%
%  Local helpers
%% ===================================================================== %%

function [t, X] = tsNx3FromSim(sim_out, name, required)
% Extracts a timeseries named "name" from sim_out and forces data to Nx3.
%
% If required = false and signal is missing/invalid, returns:
%   t = []
%   X = []

ts = [];

try
    ts = sim_out.get(name);
catch
    try
        ts = sim_out.(name);
    catch
        ts = [];
    end
end

if isempty(ts)
    if required
        error('Required signal "%s" not found in sim_out.', name);
    else
        t = [];
        X = [];
        return;
    end
end

if ~isa(ts, 'timeseries')
    if required
        error('Signal "%s" exists but is not a timeseries.', name);
    else
        t = [];
        X = [];
        return;
    end
end

t = ts.Time(:);

try
    X = forceNx3(ts.Data, numel(t));
catch ME
    if required
        error('Signal "%s": %s', name, ME.message);
    else
        t = [];
        X = [];
        return;
    end
end

end

% -------------------------------------------------------------------------

function X = forceNx3(Xraw, N)
% Converts common Simulink timeseries shapes into Nx3.
%
% Accepted examples:
%   Nx3
%   3xN
%   1x3xN
%   3x1xN
%   Nx1x3
%   Nx3x1

Xraw = double(Xraw);
X = squeeze(Xraw);

if isempty(X)
    error('Empty data.');
end

% Direct Nx3
if ismatrix(X) && size(X,1) == N && size(X,2) == 3
    return;
end

% Direct 3xN
if ismatrix(X) && size(X,1) == 3 && size(X,2) == N
    X = X.';
    return;
end

% Single sample, 1x3 or 3x1
if N == 1 && numel(X) == 3
    X = reshape(X, 1, 3);
    return;
end

% Fallback for total element count N*3
if numel(Xraw) == N*3
    sz = size(Xraw);

    % Common case: 1x3xN or 3x1xN after squeeze should already be 3xN.
    Xs = squeeze(Xraw);

    if ismatrix(Xs) && size(Xs,1) == 3 && size(Xs,2) == N
        X = Xs.';
        return;
    end

    if ismatrix(Xs) && size(Xs,1) == N && size(Xs,2) == 3
        X = Xs;
        return;
    end

    % Conservative fallback
    if sz(1) == N
        X = reshape(Xraw, N, 3);
        return;
    end
end

error('Expected Nx3 or 3xN data, got %s after squeeze with N = %d.', ...
      mat2str(size(X)), N);

end


% -------------------------------------------------------------------------

function [t, trP] = tsTraceMatrixFromSim(sim_out, name, required)
% Extracts a covariance matrix timeseries named "name" from sim_out and
% computes tr(P_k) for every sample.
%
% Accepted common shapes:
%   nxn x N    -> size n x n x N
%   N x nxn    -> size N x n x n
%   vectorized -> size N x n^2 or n^2 x N

ts = [];

try
    ts = sim_out.get(name);
catch
    try
        ts = sim_out.(name);
    catch
        ts = [];
    end
end

if isempty(ts)
    if required
        error('Required signal "%s" not found in sim_out.', name);
    else
        t = [];
        trP = [];
        return;
    end
end

if ~isa(ts, 'timeseries')
    if required
        error('Signal "%s" exists but is not a timeseries.', name);
    else
        t = [];
        trP = [];
        return;
    end
end

t = ts.Time(:);

try
    trP = forceTraceFromMatrixLog(ts.Data, numel(t));
catch ME
    if required
        error('Signal "%s": %s', name, ME.message);
    else
        t = [];
        trP = [];
        return;
    end
end

end

% -------------------------------------------------------------------------

function trP = forceTraceFromMatrixLog(Praw, N)
% Computes trace(P_k) from common Simulink matrix-log formats.

Praw = double(Praw);
P = squeeze(Praw);

if isempty(P)
    error('Empty data.');
end

sz = size(P);

% Single sample: P is n x n
if N == 1 && ismatrix(P) && size(P,1) == size(P,2)
    trP = trace(P);
    return;
end

% Case n x n x N
if ndims(P) == 3 && sz(1) == sz(2) && sz(3) == N
    trP = zeros(N,1);
    for k = 1:N
        trP(k) = trace(P(:,:,k));
    end
    return;
end

% Case N x n x n
if ndims(P) == 3 && sz(1) == N && sz(2) == sz(3)
    trP = zeros(N,1);
    for k = 1:N
        trP(k) = trace(squeeze(P(k,:,:)));
    end
    return;
end

% Case vectorized as N x n^2
if ismatrix(P) && size(P,1) == N
    n = sqrt(size(P,2));
    if abs(n - round(n)) < eps
        n = round(n);
        trP = zeros(N,1);
        for k = 1:N
            Pk = reshape(P(k,:), n, n);
            trP(k) = trace(Pk);
        end
        return;
    end
end

% Case vectorized as n^2 x N
if ismatrix(P) && size(P,2) == N
    n = sqrt(size(P,1));
    if abs(n - round(n)) < eps
        n = round(n);
        trP = zeros(N,1);
        for k = 1:N
            Pk = reshape(P(:,k), n, n);
            trP(k) = trace(Pk);
        end
        return;
    end
end

error('Expected n x n x N, N x n x n, N x n^2, or n^2 x N data, got %s with N = %d.', ...
      mat2str(size(P)), N);

end

% -------------------------------------------------------------------------

function Y = wrapToPiLocal(X)

Y = mod(X + pi, 2*pi) - pi;

end

% -------------------------------------------------------------------------

function dp_m = llhErrorToMeters(dp_llh, p_llh_ref, par_Earth)
% Converts small LLH error to local N/E/h meters.
%
% Input:
%   dp_llh = [dlat dlon dh]
%
% Output:
%   dp_m = [dN dE dh]

N = size(dp_llh,1);
dp_m = zeros(N,3);

a = par_Earth.r_e;
f = par_Earth.f;
e2 = f*(2 - f);

for k = 1:N
    lat = p_llh_ref(k,1);
    h   = p_llh_ref(k,3);

    s = sin(lat);
    den = sqrt(1 - e2*s*s);

    RN = a/den;
    RM = a*(1 - e2)/(den^3);

    dp_m(k,1) = (RM + h) * dp_llh(k,1);
    dp_m(k,2) = (RN + h) * cos(lat) * dp_llh(k,2);
    dp_m(k,3) = dp_llh(k,3);
end

end