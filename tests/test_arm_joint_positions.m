classdef test_arm_joint_positions < matlab.unittest.TestCase
    methods (Test)
        function testFirstRowIsBaseOrigin(testCase)
            dh_table = surgical_arm_dh();
            thetas = [0.1, 0.2, 0.3, 0.4];
            positions = arm_joint_positions(dh_table, thetas);
            testCase.verifyEqual(positions(1, :), [0, 0, 0], 'AbsTol', 1e-10);
        end

        function testLastRowMatchesForwardKinematicsTip(testCase)
            dh_table = surgical_arm_dh();
            thetas = [0.1, 0.2, 0.3, 0.4];
            positions = arm_joint_positions(dh_table, thetas);
            [T_end, ~] = forward_kinematics(dh_table, thetas);
            testCase.verifyEqual(positions(end, :), T_end(1:3, 4)', 'AbsTol', 1e-10);
        end

        function testEachRowMatchesTJoints(testCase)
            dh_table = surgical_arm_dh();
            thetas = [0.3, -0.1, 0.5, 0.2];
            positions = arm_joint_positions(dh_table, thetas);
            [~, T_joints] = forward_kinematics(dh_table, thetas);
            n = size(dh_table, 1);
            for i = 1:n
                testCase.verifyEqual(positions(i + 1, :), T_joints(1:3, 4, i)', 'AbsTol', 1e-10);
            end
        end

        function testNumberOfRowsMatchesJointsPlusBase(testCase)
            dh_table = surgical_arm_dh();
            thetas = [0, 0, 0, 0];
            positions = arm_joint_positions(dh_table, thetas);
            testCase.verifySize(positions, [size(dh_table, 1) + 1, 3]);
        end
    end
end
