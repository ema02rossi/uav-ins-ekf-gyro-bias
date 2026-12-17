function eul = eul_rpy_from_dcm_b_n(Cbn)
% Inverse of your dcm_b_n_from_eul() for 3-2-1 / ZYX: Cbn = Rz(psi)*Ry(th)*Rx(phi)
% where Cbn is body->NED
% Returns [phi theta psi] in rad.
    % pitch
    th = -asin( clamp(Cbn(3,1), -1, 1) );

    % handle near gimbal lock robustly
    cth = cos(th);
    if abs(cth) > 1e-8
        phi = atan2( Cbn(3,2), Cbn(3,3) );     % roll
        psi = atan2( Cbn(2,1), Cbn(1,1) );     % yaw
    else
        % gimbal lock: roll and yaw coupled; set yaw=0 and solve roll from remaining terms
        psi = 0;
        phi = atan2( -Cbn(1,2), Cbn(2,2) );
    end

    eul = [phi, th, psi];
end

function y = clamp(x, lo, hi)
    y = min(max(x,lo),hi);
end