classdef test_inverse_kinematics_multistart < matlab.unittest.TestCase
    methods (Test)
        function testStillReachesEasyTargetsInOneAttempt(testCase)
            dh_table = surgical_arm_dh();
            theta_true = [0.4, -0.3, 0.8, 0.1];
            [T_target, ~] = forward_kinematics(dh_table, theta_true);
            target_pos = T_target(1:3, 4);

            [thetas_sol, info] = inverse_kinematics_multistart(dh_table, target_pos);

            testCase.verifyTrue(info.converged);
            [T_sol, ~] = forward_kinematics(dh_table, thetas_sol);
            testCase.verifyEqual(T_sol(1:3, 4), target_pos, 'AbsTol', 1e-4);
        end

        function testRecoversKnownLocalMinimumCases(testCase)
            % These specific (seed, trial) combinations were found, via
            % the reliability study, to make plain inverse_kinematics
            % get stuck in a local dead end (final error ~0.8-0.9m)
            % despite the target being genuinely reachable and no
            % singularity present. Multistart must recover all of them.
            dh_table = surgical_arm_dh();
            rng(42);
            failing_trials = [28, 99, 149, 190];
            next_failing = 1;

            for k = 1:200
                true_thetas = (rand(1, 4) * 2 - 1) * pi / 2; %#ok<NASGU>
                [T_true, ~] = forward_kinematics(dh_table, true_thetas);
                target = T_true(1:3, 4);
                theta0 = (rand(1, 4) * 2 - 1) * pi / 2; %#ok<NASGU>

                if next_failing <= numel(failing_trials) && k == failing_trials(next_failing)
                    [~, info] = inverse_kinematics_multistart(dh_table, target);
                    testCase.verifyTrue(info.converged, ...
                        sprintf('Trial %d should converge with multistart', k));
                    next_failing = next_failing + 1;
                end
            end
        end

        function testAttemptsUsedIsOneWhenFirstGuessWorks(testCase)
            dh_table = surgical_arm_dh();
            theta_true = [0.2, 0.2, 0.2, 0.2];
            [T_target, ~] = forward_kinematics(dh_table, theta_true);
            target_pos = T_target(1:3, 4);

            [~, info] = inverse_kinematics_multistart(dh_table, target_pos);
            testCase.verifyEqual(info.attemptsUsed, 1);
        end

        function testForwardedOptionsReachInverseKinematics(testCase)
            dh_table = surgical_arm_dh();
            theta_true = [0.3, 0.1, -0.2, 0.4];
            [T_target, ~] = forward_kinematics(dh_table, theta_true);
            target_pos = T_target(1:3, 4);

            [~, info] = inverse_kinematics_multistart(dh_table, target_pos, ...
                'NumRestarts', 2, 'MaxIterations', 5);
            % With only 5 iterations allowed, convergence to 1e-6 is
            % implausible -- this just checks MaxIterations really
            % reached inverse_kinematics rather than being silently
            % dropped.
            testCase.verifyLessThanOrEqual(info.iterations, 5);
        end
    end
end
