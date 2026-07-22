function T = dh_transform(a, alpha, d, theta)
%DH_TRANSFORM Homogeneous transformation matrix between two joint frames.
%   T = DH_TRANSFORM(a, alpha, d, theta) returns the 4x4 homogeneous
%   transformation matrix from link frame i-1 to link frame i, using the
%   standard Denavit-Hartenberg convention:
%
%       T = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
%
%   Parameters (Denavit-Hartenberg, per joint):
%       a     - link length:  distance along x_i from z_{i-1} to z_i
%       alpha - link twist:   angle from z_{i-1} to z_i, measured about x_i
%       d     - link offset:  distance along z_{i-1} from x_{i-1} to x_i
%       theta - joint angle:  angle from x_{i-1} to x_i, measured about z_{i-1}
%
%   For a revolute joint (our case), theta is the variable that changes
%   as the joint rotates; a, alpha, d are fixed by the arm's geometry.

    ct = cos(theta);
    st = sin(theta);
    ca = cos(alpha);
    sa = sin(alpha);

    T = [ct, -st*ca,  st*sa, a*ct;
         st,  ct*ca, -ct*sa, a*st;
          0,     sa,     ca,    d;
          0,      0,      0,    1];
end
