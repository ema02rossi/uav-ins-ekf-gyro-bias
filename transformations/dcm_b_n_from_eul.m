function Cbn = dcm_b_n_from_eul(eul)
%DCM_B_N_FROM_EUL  Body -> NED DCM from 3-2-1 Euler angles
% eul = [phi; theta; psi] (rad)

phi = eul(1);
th  = eul(2);
psi = eul(3);

cph = cos(phi); sph = sin(phi);
cth = cos(th);  sth = sin(th);
cps = cos(psi); sps = sin(psi);

% Cbn = Rz(psi)*Ry(theta)*Rx(phi)
Cbn = [ cps*cth,  cps*sth*sph - sps*cph,  cps*sth*cph + sps*sph;
        sps*cth,  sps*sth*sph + cps*cph,  sps*sth*cph - cps*sph;
       -sth,      cth*sph,                cth*cph               ];
end
