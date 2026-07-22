function animate_arm()
%ANIMATE_ARM Move the arm from a start configuration to a target
%point, checking for collision with a virtual obstacle at every step
%along the way, and save the result as a GIF plus a final snapshot.

    this_dir = fileparts(mfilename('fullpath'));
    addpath(fullfile(this_dir, '..', 'src'));

    dh_table = surgical_arm_dh();

    theta_start = [0, -0.3, 0.5, 0];
    target_pos = [0.35, 0.35, 0.3];

    [thetas_goal, ik_info] = inverse_kinematics(dh_table, target_pos, theta_start);
    fprintf('IK converged: %d, iterations: %d, final error: %.6f m\n', ...
        ik_info.converged, ik_info.iterations, ik_info.finalError);

    obstacle_center = [0.15, 0.3, 0.85];
    obstacle_radius = 0.15;

    n_steps = 40;
    n_joints = numel(theta_start);
    trajectory = zeros(n_steps, n_joints);
    for i = 1:n_joints
        trajectory(:, i) = linspace(theta_start(i), thetas_goal(i), n_steps);
    end

    results_dir = fullfile(this_dir, '..', 'results');
    if ~exist(results_dir, 'dir')
        mkdir(results_dir);
    end
    gif_path = fullfile(results_dir, 'arm_animation.gif');

    fig = figure('Color', 'w', 'Position', [100, 100, 700, 600]);
    any_collision = false;
    for step = 1:n_steps
        thetas = trajectory(step, :);
        positions = arm_joint_positions(dh_table, thetas);
        [is_collision, hit_index] = check_collision(positions, obstacle_center, obstacle_radius);
        if is_collision
            any_collision = true;
            % hit_index is a row into arm_joint_positions: row 1 = base,
            % row i+1 = joint i -- so hit_index-1 is the joint number.
            fprintf('Step %d: COLLISION near joint %d\n', step, hit_index - 1);
        end

        clf(fig);
        plot_arm(dh_table, thetas, 'Obstacle', [obstacle_center, obstacle_radius], 'Target', target_pos);
        if is_collision
            status_text = 'COLLISION!';
        else
            status_text = 'clear';
        end
        title(sprintf('Step %d/%d -- %s', step, n_steps, status_text));
        xlim([-0.2, 0.8]); ylim([-0.2, 0.8]); zlim([0, 0.8]);
        drawnow;

        frame = getframe(fig);
        [imind, cm] = rgb2ind(frame2im(frame), 256);
        if step == 1
            imwrite(imind, cm, gif_path, 'gif', 'LoopCount', Inf, 'DelayTime', 0.08);
        else
            imwrite(imind, cm, gif_path, 'gif', 'WriteMode', 'append', 'DelayTime', 0.08);
        end
    end

    snapshot_path = fullfile(results_dir, 'arm_final_pose.png');
    saveas(fig, snapshot_path);

    fprintf('\nAny collision during motion: %d\n', any_collision);
    fprintf('Saved animation to %s\n', gif_path);
    fprintf('Saved final snapshot to %s\n', snapshot_path);
end
