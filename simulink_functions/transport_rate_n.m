function w_en_n = transport_rate_n(v_n, llh)
%TRANSPORT_RATE_N  Transport rate of navigation frame in NED
%
% INPUTS:
%   v_n : [1x3] or [3x1] velocity in NED [m/s]
%         v_n = [v_N v_E v_D]
%   llh : [1x3] or [3x1] [lat lon h]
%         lat, lon in rad, h in meters
%
% OUTPUT:
%   w_en_n : [3x1] rad/s (NED)

    lat = llh(1);
    h   = llh(3);

    % WGS-84 constants
    a  = 6378137.0;                 % semi-major axis
    f  = 1 / 298.257223563;
    e2 = f * (2 - f);

    sinL = sin(lat);
    cosL = cos(lat);

    % Radii of curvature
    R_N = a * (1 - e2) / (1 - e2*sinL^2)^(3/2);   % meridian
    R_E = a / sqrt(1 - e2*sinL^2);                % transverse

    vN = v_n(1);
    vE = v_n(2);
    vD = v_n(3);

    w_en_n = [ ...
         vE / (R_E + h); ...
        -vN / (R_N + h); ...
        -vE * tan(lat) / (R_E + h) ];
end
