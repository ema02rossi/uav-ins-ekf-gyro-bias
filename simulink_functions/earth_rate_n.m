function w_ie_n = earth_rate_n(lat)
%EARTH_RATE_N  Earth rotation rate expressed in NED frame
%
% INPUT:
%   lat : geodetic latitude [rad]
%
% OUTPUT:
%   w_ie_n : [3x1] rad/s (NED)

    omega_ie = 7.292115e-5;   % [rad/s] Earth rotation

    w_ie_n = [ ...
        omega_ie * cos(lat);   % North
        0;                     % East
       -omega_ie * sin(lat) ]; % Down
end
