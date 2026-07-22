function positions = arm_joint_positions(dh_table, thetas)
%ARM_JOINT_POSITIONS 3D positions of the base and every joint, in order.
%   POSITIONS = ARM_JOINT_POSITIONS(DH_TABLE, THETAS) returns an
%   (N+1)x3 matrix: row 1 is the base origin [0 0 0], and row i+1 is
%   the position of joint i (so the last row is the tip position).
%   Meant for plotting the arm as a chain of connected segments.

    [~, T_joints] = forward_kinematics(dh_table, thetas);
    n = size(dh_table, 1);
    positions = zeros(n + 1, 3);
    positions(1, :) = [0, 0, 0];
    for i = 1:n
        positions(i + 1, :) = T_joints(1:3, 4, i)';
    end
end
