function geod = trasf_ecef2geod(ecef)

    % This function converts ECEF coordinates [m; m; m] to geodetic coordinates "geod" [°, °, m]
        
    global re rp e2 ep2 
    
    X = ecef(1);
    Y = ecef(2);
    Z = ecef(3);
    
    lon = atan2(Y, X);  % longitude [°]
    
    r = sqrt(X^2 + Y^2);
    theta = atan2(Z*re, r*rp);
    
    lat = atan2(Z + ep2*rp*(sin(theta))^3, r - e2*re*(cos(theta))^3);   % latitude [°]
    
    N = re/sqrt(1 - e2*sin(lat)^2);  % meridian curvature radius
    
    h = r/cos(lat) - N;  % altitude [m]
    
    lat = rad2deg(lat);
    lon = rad2deg(lon);
    
    
    geod = [lat, lon, h];

end
