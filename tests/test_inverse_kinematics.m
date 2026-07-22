classdef test_inverse_kinematics < matlab.unittest.TestCase
    methods (Test)
        function testRoundTripReachesKnownReachableTarget(testCase)
            % Pick a known joint configuration, compute where its tip
            % is via forward kinematics -- that point is GUARANTEED
            % reachable by construction. Then solve IK from a
            % different starting guess and check we get back to that
            % same tip position. (Not necessarily the same joint
            % angles -- multiple joint configurations can reach the
            % same point -- so we only check the position, which is
            % the actual guarantee inverse_kinematics makes.)
            dh_table = surgical_arm_dh();
            theta_true = [0.4, -0.3, 0.8, 0.1];
            [T_target, ~] = forward_kinematics(dh_table, theta_true);
            target_pos = T_target(1:3, 4);

            theta0 = [0, 0, 0, 0];  % deliberately different starting guess
            [thetas_sol, info] = inverse_kinematics(dh_table, target_pos, theta0);

            testCase.verifyTrue(info.converged);
            [T_sol, ~] = forward_kinematics(dh_table, thetas_sol);
            testCase.verifyEqual(T_sol(1:3, 4), target_pos, 'AbsTol', 1e-4);
        end

        function testInfoReportsFinalErrorConsistently(testCase)
            dh_table = surgical_arm_dh();
            theta_true = [0.1, 0.5, -0.2, 0.3];
            [T_target, ~] = forward_kinematics(dh_table, theta_true);
            target_pos = T_target(1:3, 4);

            [thetas_sol, info] = inverse_kinematics(dh_table, target_pos, [0.2, 0.2, 0.2, 0.2]);

            [T_sol, ~] = forward_kinematics(dh_table, thetas_sol);
            actual_err = norm(target_pos - T_sol(1:3, 4));
            testCase.verifyEqual(info.finalError, actual_err, 'AbsTol', 1e-10);
        end

        function testUnreachableTargetHonestlyReportsNotConverged(testCase)
            % A point far outside the arm's maximum reach cannot be
            % hit -- the solver must say so via info.converged, not
            % silently return a wrong answer.
            dh_table = surgical_arm_dh();
            max_reach = sum(dh_table(:, 1)) + 1;  % generous upper bound
            unreachable_target = [max_reach * 5; 0; 0];

            [~, info] = inverse_kinematics(dh_table, unreachable_target, [0, 0, 0, 0], ...
                'MaxIterations', 100);

            testCase.verifyFalse(info.converged);
            testCase.verifyGreaterThan(info.finalError, 1e-3);
        end
    end
end
