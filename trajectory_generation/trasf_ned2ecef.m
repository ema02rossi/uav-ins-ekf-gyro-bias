function ecef = trasf_ned2ecef(ned, origin_ecef, origin_ned_lat, origin_ned_lon)

    % This function converts NED coordinates "geod" [°, °, m] to ECEF coordinates [m; m; m]

    phi = deg2rad(origin_ned_lat);
    lambda = deg2rad(origin_ned_lon);

    R_ecef2ned = [-sin(phi)*cos(lambda) -sin(phi)*sin(lambda) cos(phi);  % rotation matrix from NED to ECEF
                  -sin(lambda)           cos(lambda)             0;
                  -cos(phi)*cos(lambda) -cos(phi)*sin(lambda) -sin(phi)];
    
    ecef = origin_ecef' + R_ecef2ned' * ned';  % (origin_ecef = NED System origin in ECEF coordinates)
    
end