function [is_collision, hit_index] = check_collision(points, obstacle_center, obstacle_radius)
%CHECK_COLLISION Check whether any of a set of 3D points lies inside a
%spherical obstacle (the "virtual barrier").
%   [IS_COLLISION, HIT_INDEX] = CHECK_COLLISION(POINTS, OBSTACLE_CENTER, OBSTACLE_RADIUS)
%   POINTS is an Mx3 matrix (e.g. one row per arm joint, from
%   ARM_JOINT_POSITIONS). OBSTACLE_CENTER is a 1x3 or 3x1 point.
%
%   IS_COLLISION is true if any point is within OBSTACLE_RADIUS of the
%   obstacle center (touching the boundary counts as a collision --
%   safer to be conservative). HIT_INDEX is the row index of the
%   first colliding point, or 0 if there is no collision.

    obstacle_center = obstacle_center(:)';
    distances = sqrt(sum((points - obstacle_center) .^ 2, 2));
    hit_index = find(distances <= obstacle_radius, 1, 'first');
    is_collision = ~isempty(hit_index);
    if isempty(hit_index)
        hit_index = 0;
    end
end
