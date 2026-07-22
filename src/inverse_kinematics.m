function [thetas_sol, info] = inverse_kinematics(dh_table, target_pos, theta0, varargin)
%INVERSE_KINEMATICS Numerically solve for joint angles that place the
%tip at a target 3D position.
%   [THETAS_SOL, INFO] = INVERSE_KINEMATICS(DH_TABLE, TARGET_POS, THETA0)
%   starts from joint angles THETA0 and iteratively adjusts them, using
%   the position Jacobian, until the tip (per FORWARD_KINEMATICS)
%   reaches TARGET_POS (a 3x1 point) or the iteration limit is hit.
%
%   Method: damped least squares (Levenberg-Marquardt-style). A plain
%   Jacobian pseudo-inverse blows up near singularities (e.g. the arm
%   fully stretched out) -- the damping term trades a little accuracy
%   for numerical stability in exactly those configurations.
%
%   Name-value options:
%       'MaxIterations' (default 200)
%       'Tolerance'      (default 1e-6 meters)
%       'Damping'        (default 0.01)
%
%   INFO is a struct: converged (logical), iterations, finalError (the
%   remaining distance to the target when iteration stopped). INFO
%   always tells the truth about whether the target was actually
%   reached -- callers must check it rather than assume success.

    p = inputParser;
    addParameter(p, 'MaxIterations', 200);
    addParameter(p, 'Tolerance', 1e-6);
    addParameter(p, 'Damping', 0.01);
    parse(p, varargin{:});
    opts = p.Results;

    thetas = theta0(:);
    target_pos = target_pos(:);
    lambda = opts.Damping;

    converged = false;
    iter = 0;
    for iter = 1:opts.MaxIterations
        [T_end, ~] = forward_kinematics(dh_table, thetas);
        p_end = T_end(1:3, 4);
        err = target_pos - p_end;

        if norm(err) < opts.Tolerance
            converged = true;
            break;
        end

        J = position_jacobian(dh_table, thetas);
        % Damped least squares step: dtheta = J' * (J*J' + lambda^2*I)^-1 * err
        dtheta = J' * ((J * J' + lambda^2 * eye(3)) \ err);
        thetas = thetas + dtheta;
    end

    [T_final, ~] = forward_kinematics(dh_table, thetas);
    final_err = norm(target_pos - T_final(1:3, 4));

    thetas_sol = thetas;
    info = struct('converged', converged, 'iterations', iter, 'finalError', final_err);
end
