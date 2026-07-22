function [T_end, T_joints] = forward_kinematics(dh_table, thetas)
%FORWARD_KINEMATICS End-effector pose from joint angles.
%   [T_END, T_JOINTS] = FORWARD_KINEMATICS(DH_TABLE, THETAS) chains the
%   per-joint DH transformations to find the pose of the arm's tip.
%
%   DH_TABLE is an Nx3 matrix, one row per joint: [a, alpha, d] (the
%   fixed geometry). THETAS is a 1xN or Nx1 vector of joint angles (the
%   variable that changes as the robot moves).
%
%   T_END is the 4x4 homogeneous transform of the tool tip in the base
%   frame. T_JOINTS is a 4x4xN array with the pose of every joint along
%   the way (frame 0 = base is not included), useful for plotting the
%   arm later.

    n = size(dh_table, 1);
    if numel(thetas) ~= n
        error('forward_kinematics:sizeMismatch', ...
            'thetas must have %d elements, one per joint in dh_table', n);
    end

    T_joints = zeros(4, 4, n);
    T = eye(4);
    for i = 1:n
        a = dh_table(i, 1);
        alpha = dh_table(i, 2);
        d = dh_table(i, 3);
        theta = thetas(i);
        T = T * dh_transform(a, alpha, d, theta);
        T_joints(:, :, i) = T;
    end
    T_end = T;
end
