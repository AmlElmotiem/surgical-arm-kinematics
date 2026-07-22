classdef test_forward_kinematics < matlab.unittest.TestCase
    methods (Test)
        function testSingleJointMatchesDhTransformDirectly(testCase)
            dh_table = [0.4, 0, 0];  % a, alpha, d for one joint
            theta = 0.7;
            [T_end, T_joints] = forward_kinematics(dh_table, theta);
            expected = dh_transform(0.4, 0, 0, 0.7);
            testCase.verifyEqual(T_end, expected, 'AbsTol', 1e-10);
            testCase.verifyEqual(T_joints(:, :, 1), expected, 'AbsTol', 1e-10);
        end

        function testChainingMatchesManualMultiplication(testCase)
            % Build the expected result by manually multiplying
            % dh_transform() calls one at a time -- this checks that
            % forward_kinematics' loop/indexing logic is correct,
            % independent of whether the underlying formula is right
            % (that's already covered by test_dh_transform).
            dh_table = [0.0, pi/2, 0.5;
                        0.4, 0.0,  0.0;
                        0.3, 0.0,  0.0];
            thetas = [0.3, -0.5, 1.1];
            [T_end, T_joints] = forward_kinematics(dh_table, thetas);

            T1 = dh_transform(dh_table(1,1), dh_table(1,2), dh_table(1,3), thetas(1));
            T2 = T1 * dh_transform(dh_table(2,1), dh_table(2,2), dh_table(2,3), thetas(2));
            T3 = T2 * dh_transform(dh_table(3,1), dh_table(3,2), dh_table(3,3), thetas(3));

            testCase.verifyEqual(T_end, T3, 'AbsTol', 1e-10);
            testCase.verifyEqual(T_joints(:, :, 1), T1, 'AbsTol', 1e-10);
            testCase.verifyEqual(T_joints(:, :, 2), T2, 'AbsTol', 1e-10);
            testCase.verifyEqual(T_joints(:, :, 3), T3, 'AbsTol', 1e-10);
        end

        function testErrorOnSizeMismatch(testCase)
            dh_table = [0.4, 0, 0; 0.3, 0, 0];
            testCase.verifyError( ...
                @() forward_kinematics(dh_table, [0.1, 0.2, 0.3]), ...
                'forward_kinematics:sizeMismatch');
        end

        function testEndEffectorIsAValidRigidTransform(testCase)
            dh_table = surgical_arm_dh();
            thetas = [0.2, -0.4, 0.9, 0.1];
            [T_end, ~] = forward_kinematics(dh_table, thetas);
            R = T_end(1:3, 1:3);
            testCase.verifyEqual(R * R', eye(3), 'AbsTol', 1e-10);
            testCase.verifyEqual(det(R), 1, 'AbsTol', 1e-10);
        end
    end
end
