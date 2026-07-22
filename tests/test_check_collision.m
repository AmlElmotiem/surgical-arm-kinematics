 classdef test_check_collision < matlab.unittest.TestCase
    % Boundary-value-style tests: the interesting cases are exactly at
    % the edge of the obstacle radius, not just "clearly inside/outside".

    methods (Test)
        function testNoCollisionWhenFarAway(testCase)
            points = [0 0 0; 1 1 1; 2 2 2];
            [is_collision, hit_index] = check_collision(points, [10, 10, 10], 0.5);
            testCase.verifyFalse(is_collision);
            testCase.verifyEqual(hit_index, 0);
        end

        function testCollisionWhenPointInsideSphere(testCase)
            points = [0 0 0; 1 1 1; 2 2 2];
            [is_collision, hit_index] = check_collision(points, [1, 1, 1], 0.5);
            testCase.verifyTrue(is_collision);
            testCase.verifyEqual(hit_index, 2);
        end

        function testBoundaryPointCountsAsCollision(testCase)
            % Exactly on the sphere's surface: distance == radius.
            % We treat this as a collision (conservative/safer choice).
            points = [2, 0, 0];
            [is_collision, ~] = check_collision(points, [0, 0, 0], 2.0);
            testCase.verifyTrue(is_collision);
        end

        function testJustOutsideBoundaryIsNotCollision(testCase)
            points = [2.001, 0, 0];
            [is_collision, ~] = check_collision(points, [0, 0, 0], 2.0);
            testCase.verifyFalse(is_collision);
        end

        function testReturnsFirstCollidingIndexOnly(testCase)
            points = [5 5 5; 0 0 0; 0.1 0 0];
            [is_collision, hit_index] = check_collision(points, [0, 0, 0], 1.0);
            testCase.verifyTrue(is_collision);
            testCase.verifyEqual(hit_index, 2);
        end
    end
end
