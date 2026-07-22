classdef test_position_jacobian < matlab.unittest.TestCase
    % We validate the analytic Jacobian against finite differences:
    % nudge each joint angle by a tiny amount, see how much the tip
    % actually moves, and compare that to what the Jacobian predicts.
    % This checks the formula itself, independent of trusting the
    % cross-product derivation by eye.

    methods (Test)
        function testMatchesFiniteDifferences(testCase)
            dh_table = surgical_arm_dh();
            thetas = [0.3, -0.6, 0.9, 0.2];

            J_analytic = position_jacobian(dh_table, thetas);

            eps_fd = 1e-6;
            n = numel(thetas);
            J_numeric = zeros(3, n);
            [T0, ~] = forward_kinematics(dh_table, thetas);
            p0 = T0(1:3, 4);

            for i = 1:n
                perturbed = thetas;
                perturbed(i) = perturbed(i) + eps_fd;
                [T1, ~] = forward_kinematics(dh_table, perturbed);
                p1 = T1(1:3, 4);
                J_numeric(:, i) = (p1 - p0) / eps_fd;
            end

            testCase.verifyEqual(J_analytic, J_numeric, 'AbsTol', 1e-4);
        end

        function testSingleJointMatchesHandDerivation(testCase)
            % For a single joint at the origin rotating about z with
            % link length a, the tip sweeps a circle of radius a. Moving
            % the tip should therefore be tangent to that circle: for
            % theta=0 (tip along +x), velocity direction must be +y.
            dh_table = [1.0, 0, 0];  % a=1, alpha=0, d=0
            thetas = 0;
            J = position_jacobian(dh_table, thetas);
            testCase.verifyEqual(J, [0; 1; 0], 'AbsTol', 1e-10);
        end
    end
end
