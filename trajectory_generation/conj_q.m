function Q_conj = conj_q(Q)
%CONJ_Q Conjugate of a quaternion.
%
%   Q_conj = conj_q(Q)
%
%   Input:
%       Q      quaternion in vector form [q0 q1 q2 q3]
%
%   Output:
%       Q_conj conjugated quaternion [q0 -q1 -q2 -q3]
%
%   The scalar part q0 is unchanged, while the vector part is negated.

    Q_conj = Q;
    Q_conj(2:4) = -Q_conj(2:4);

end