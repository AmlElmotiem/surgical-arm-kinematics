function h = plot_arm(dh_table, thetas, varargin)
%PLOT_ARM Draw the robot arm as a chain of connected segments in 3D.
%   H = PLOT_ARM(DH_TABLE, THETAS) plots into the current axes and
%   returns a struct of graphics handles.
%
%   Name-value options:
%       'Obstacle'  [cx, cy, cz, radius] draws a translucent sphere
%                   (the virtual collision barrier)
%       'Target'    3x1/1x3 point marked with an X (the IK goal)
%       'LineColor' default teal, matches the portfolio's style

    p = inputParser;
    addParameter(p, 'Obstacle', []);
    addParameter(p, 'Target', []);
    addParameter(p, 'LineColor', [0.06, 0.42, 0.42]);
    parse(p, varargin{:});
    opts = p.Results;

    positions = arm_joint_positions(dh_table, thetas);

    h = struct();
    h.link = plot3(positions(:, 1), positions(:, 2), positions(:, 3), ...
        '-o', 'LineWidth', 3, 'Color', opts.LineColor, ...
        'MarkerFaceColor', opts.LineColor, 'MarkerSize', 6);
    hold on;
    h.base = plot3(0, 0, 0, 's', 'MarkerSize', 10, ...
        'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'k');
    h.tip = plot3(positions(end, 1), positions(end, 2), positions(end, 3), ...
        'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.72, 0.39, 0.12], 'MarkerEdgeColor', 'none');

    if ~isempty(opts.Target)
        t = opts.Target(:);
        h.target = plot3(t(1), t(2), t(3), 'x', 'MarkerSize', 14, ...
            'LineWidth', 3, 'Color', [0.18, 0.48, 0.31]);
    end

    if ~isempty(opts.Obstacle)
        center = opts.Obstacle(1:3);
        radius = opts.Obstacle(4);
        [X, Y, Z] = sphere(20);
        h.obstacle = surf(X * radius + center(1), Y * radius + center(2), Z * radius + center(3), ...
            'FaceAlpha', 0.2, 'FaceColor', [0.72, 0.19, 0.12], 'EdgeColor', 'none');
    end

    axis equal;
    grid on;
    xlabel('x'); ylabel('y'); zlabel('z');
    view(45, 20);
    hold off;
end

