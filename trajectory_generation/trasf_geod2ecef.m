function ecef = trasf_geod2ecef(geod)
    
    % This function converts geodetic coordinates "geod" [°, °, m] to ECEF coordinates [m; m; m]
     
    global re e2  

    lat = deg2rad(geod(1));
    lon = deg2rad(geod(2));
    alt = geod(3);

    N = re/sqrt(1 - e2*(sin(lat))^2);  % meridian curvature radius

    X = (N + alt)*cos(lat)*cos(lon);
    Y = (N + alt)*cos(lat)*sin(lon);
    Z = ((1 - e2)*N + alt)*sin(lat);
    

    ecef = [X, Y, Z];

    end

