classdef test_dh_transform < matlab.unittest.TestCase
    % Tests for dh_transform.m: check known, hand-verifiable special
    % cases rather than trusting the formula blindly.

    methods (Test)
        function testIdentityWhenAllParamsZero(testCase)
            T = dh_transform(0, 0, 0, 0);
            testCase.verifyEqual(T, eye(4), 'AbsTol', 1e-10);
        end

        function testPureTranslationAlongX(testCase)
            T = dh_transform(2, 0, 0, 0);
            expected = eye(4);
            expected(1,4) = 2;
            testCase.verifyEqual(T, expected, 'AbsTol', 1e-10);
        end

        function testPureTranslationAlongZ(testCase)
            T = dh_transform(0, 0, 3, 0);
            expected = eye(4);
            expected(3,4) = 3;
            testCase.verifyEqual(T, expected, 'AbsTol', 1e-10);
        end

        function testRotationAboutZByTheta(testCase)
            theta = pi/2;
            T = dh_transform(0, 0, 0, theta);
            expected = eye(4);
            expected(1:2,1:2) = [cos(theta), -sin(theta); sin(theta), cos(theta)];
            testCase.verifyEqual(T, expected, 'AbsTol', 1e-10);
        end

        function testRotationAboutXByAlpha(testCase)
            alpha = pi/2;
            T = dh_transform(0, alpha, 0, 0);
            expected = eye(4);
            expected(2:3,2:3) = [cos(alpha), -sin(alpha); sin(alpha), cos(alpha)];
            testCase.verifyEqual(T, expected, 'AbsTol', 1e-10);
        end

        function testResultIsAValidRigidTransform(testCase)
            % For arbitrary parameters, the rotation block must be a
            % proper rotation matrix: orthonormal (R*R' = I) with
            % determinant +1 (no reflection).
            T = dh_transform(1.5, 0.3, 0.7, 1.2);
            R = T(1:3, 1:3);
            testCase.verifyEqual(R * R', eye(3), 'AbsTol', 1e-10);
            testCase.verifyEqual(det(R), 1, 'AbsTol', 1e-10);
            testCase.verifyEqual(T(4, :), [0, 0, 0, 1], 'AbsTol', 1e-10);
        end
    end
end
