function ned = trasf_ecef2ned(ecef, origin_ecef, origin_ned_lat, origin_ned_lon)

    % This function converts ECEF coordinates [m; m; m] to NED coordinates "geod" [°, °, m]

    phi = deg2rad(origin_ned_lat); 
    lambda = deg2rad(origin_ned_lon);

    R_ned2ecef = [-sin(phi)*cos(lambda) -sin(phi)*sin(lambda) cos(phi);       % rotation matrix from NED to ECEF
                  -sin(lambda)           cos(lambda)             0;
                  -cos(phi)*cos(lambda) -cos(phi)*sin(lambda) -sin(phi)];
    
    R_ecef2ned = R_ned2ecef';  % rotation matrix from ECEF to NED

    delta_ecef = ecef' - origin_ecef';  % in ECEF coordinates, (origin_ecef = NED System origin in ECEF coordinates)

    
    ned = R_ecef2ned * delta_ecef;
    ned = ned';
    
end
