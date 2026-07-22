function dh_table = surgical_arm_dh()
%SURGICAL_ARM_DH Fixed DH geometry [a, alpha, d] for our example arm.
%   This is an illustrative 4-revolute-joint teaching model (not a
%   copy of any specific commercial surgical robot), chosen to have a
%   real 3D reach: joint 1 rotates the whole arm about the base
%   (twisted 90 deg so joints 2-3 sweep in a vertical plane), joints 2
%   and 3 are the "shoulder"/"elbow" links, and joint 4 is a wrist
%   twist near the tip.
%
%   Returns an Nx3 matrix, one row [a, alpha, d] per joint. Joint
%   angles (theta) are supplied separately to FORWARD_KINEMATICS/
%   INVERSE_KINEMATICS, since theta is the variable, controllable
%   quantity -- a, alpha, d are fixed by the arm's construction.

    dh_table = [
        0.0,  pi/2, 0.5;   % joint 1: base rotation, twisted to vertical plane
        0.4,  0.0,  0.0;   % joint 2: "shoulder" link, length 0.4 m
        0.3,  0.0,  0.0;   % joint 3: "elbow" link, length 0.3 m
        0.0,  pi/2, 0.1    % joint 4: wrist twist, short offset to the tip
    ];
end
