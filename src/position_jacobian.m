function J = position_jacobian(dh_table, thetas)
%POSITION_JACOBIAN Geometric Jacobian (position part only) for a
%revolute-joint arm.
%   J = POSITION_JACOBIAN(DH_TABLE, THETAS) returns a 3xN matrix. Column
%   i tells you the linear velocity of the tip if joint i's angle
%   increases at unit rate (all other joints held fixed):
%
%       J(:, i) = cross(z_{i-1}, p_end - p_{i-1})
%
%   where z_{i-1} is joint i's rotation axis (expressed in the base
%   frame) and p_{i-1} is joint i's own origin -- both taken *before*
%   joint i moves, since that's the axis joint i actually rotates
%   about. p_end is the current tip position.
%
%   This only captures the tip's linear velocity, not its angular
%   velocity -- sufficient for position-only inverse kinematics (hit a
%   3D target point), which is what INVERSE_KINEMATICS.m solves.

    n = size(dh_table, 1);
    [T_end, T_joints] = forward_kinematics(dh_table, thetas);
    p_end = T_end(1:3, 4);

    J = zeros(3, n);
    for i = 1:n
        if i == 1
            % Frame 0 = base frame: z-axis is [0;0;1], origin is [0;0;0]
            z_prev = [0; 0; 1];
            p_prev = [0; 0; 0];
        else
            z_prev = T_joints(1:3, 3, i - 1);  % 3rd column of R = z-axis
            p_prev = T_joints(1:3, 4, i - 1);
        end
        J(:, i) = cross(z_prev, p_end - p_prev);
    end
end
