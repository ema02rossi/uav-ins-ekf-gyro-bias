function Q = q_multi(Q1, Q2)
%Q_MULTI Quaternion multiplication.
%
%   Q = q_multi(Q1, Q2)
%
%   Inputs:
%       Q1 = [q0 q1 q2 q3]
%       Q2 = [p0 p1 p2 p3]
%
%   Output:
%       Q  = Q1 * Q2 = [s x y z]
%
%   Convention:
%       scalar-first quaternion format: [w x y z]

    % Components of first quaternion
    w1 = Q1(1);
    x1 = Q1(2);
    y1 = Q1(3);
    z1 = Q1(4);

    % Components of second quaternion
    w2 = Q2(1);
    x2 = Q2(2);
    y2 = Q2(3);
    z2 = Q2(4);

    % Hamilton product
    w = w1*w2 - x1*x2 - y1*y2 - z1*z2;
    x = w1*x2 + x1*w2 + y1*z2 - z1*y2;
    y = w1*y2 - x1*z2 + y1*w2 + z1*x2;
    z = w1*z2 + x1*y2 - y1*x2 + z1*w2;

    Q = [w x y z];

end