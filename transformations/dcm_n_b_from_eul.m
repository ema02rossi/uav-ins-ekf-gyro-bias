function Cnb = dcm_n_b_from_eul(eul)
%DCM_N_B_FROM_EUL  NED -> body DCM from 3-2-1 Euler angles
Cnb = dcm_b_n_from_eul(eul).';
end
