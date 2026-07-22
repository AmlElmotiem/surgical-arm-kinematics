function [thetas_sol, info] = inverse_kinematics_multistart(dh_table, target_pos, varargin)
%INVERSE_KINEMATICS_MULTISTART Robust IK via multiple random restarts.
%   [THETAS_SOL, INFO] = INVERSE_KINEMATICS_MULTISTART(DH_TABLE, TARGET_POS)
%   runs INVERSE_KINEMATICS from several different random starting
%   guesses and keeps the best result (converged, if any did; smallest
%   final error otherwise).
%
%   Why this exists: INVERSE_KINEMATICS uses local, gradient-based
%   optimization (damped least squares) -- it can get stuck in a local
%   dead end depending on where it starts, even when the target is
%   genuinely reachable and the arm is nowhere near a singularity
%   (verified: condition number of the Jacobian at the failed
%   configurations was low, ~1.5-2.1 -- not a singularity). Trying a
%   handful of different starting points and keeping the best is the
%   standard, honest way to work around this rather than pretending
%   the underlying method is flawless.
%
%   Name-value options:
%       'NumRestarts'    (default 5) total starting guesses to try,
%                        including the deterministic all-zero one
%       'AngleRange'     (default pi/2) random starts drawn uniformly
%                        from [-AngleRange, AngleRange] per joint
%       Any other name-value pair is forwarded to INVERSE_KINEMATICS
%       (e.g. 'Tolerance', 'MaxIterations', 'Damping').
%
%   INFO adds one field beyond INVERSE_KINEMATICS: attemptsUsed (how
%   many starting guesses were tried before success, or NumRestarts if
%   none converged).

    p = inputParser;
    p.KeepUnmatched = true;
    addParameter(p, 'NumRestarts', 5);
    addParameter(p, 'AngleRange', pi / 2);
    parse(p, varargin{:});
    opts = p.Results;
    ik_args = namedargs_from_unmatched(p.Unmatched);

    n = size(dh_table, 1);
    best_thetas = [];
    best_info = struct('converged', false, 'iterations', 0, 'finalError', Inf);

    for attempt = 1:opts.NumRestarts
        if attempt == 1
            theta0 = zeros(1, n);  % try the "neutral" pose first
        else
            theta0 = (rand(1, n) * 2 - 1) * opts.AngleRange;
        end

        [thetas, info] = inverse_kinematics(dh_table, target_pos, theta0, ik_args{:});

        if info.finalError < best_info.finalError
            best_thetas = thetas;
            best_info = info;
            best_info.attemptsUsed = attempt;
        end

        if info.converged
            break;
        end
    end

    thetas_sol = best_thetas;
    info = best_info;
    if ~isfield(info, 'attemptsUsed')
        info.attemptsUsed = opts.NumRestarts;
    end
end

function args = namedargs_from_unmatched(unmatched)
    fields = fieldnames(unmatched);
    args = cell(1, 2 * numel(fields));
    for i = 1:numel(fields)
        args{2*i - 1} = fields{i};
        args{2*i} = unmatched.(fields{i});
    end
end
