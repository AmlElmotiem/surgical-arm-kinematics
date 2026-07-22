# surgical-arm-kinematics

Forward and inverse kinematics for a surgical robot arm, built entirely
from scratch in MATLAB — no robotics toolbox required for the actual
math (though results are cross-checkable against the Robotics System
Toolbox, which is installed but intentionally not used for the core
algorithm, to make sure the underlying math is actually understood
rather than delegated to a black box).

This completes a small "surgical robotics" trilogy alongside
[`nav-testbed`](https://github.com/AmlElmotiem/nav-testbed) (marker
tracking) and
[`surgical-path-planning`](https://github.com/AmlElmotiem/surgical-path-planning)
(obstacle avoidance): tracking finds *where* a target is, path
planning finds a *safe route* there, and this project answers the
last question — *what must each joint actually do* to get the tip
there.

![Arm reaching its target, obstacle clear](results/arm_final_pose.png)

## What it does

- **`dh_transform.m`** — the 4x4 homogeneous transformation matrix
  between two consecutive joint frames, from the four
  Denavit-Hartenberg parameters (a, alpha, d, theta).
- **`forward_kinematics.m`** + **`surgical_arm_dh.m`** — chains the
  per-joint transforms for a 4-revolute-joint example arm to find the
  tool tip's position and orientation from the joint angles.
- **`position_jacobian.m`** — the geometric Jacobian (position part):
  how the tip moves for a small change in each joint angle. Verified
  against finite-difference numerical differentiation, not just
  trusted by derivation.
- **`inverse_kinematics.m`** — numerically solves for the joint angles
  that place the tip at a target 3D point, via damped least squares
  (Levenberg-Marquardt-style). Honestly reports whether it actually
  converged rather than silently returning a wrong answer.
- **`inverse_kinematics_multistart.m`** — see "What we found" below.
- **`arm_joint_positions.m`** / **`check_collision.m`** / **`plot_arm.m`**
  — extract joint positions for plotting, check them against a
  spherical virtual barrier, and draw the arm in 3D.
- **`scripts/animate_arm.m`** — moves the arm from a start pose to a
  target, checking for collision with a virtual obstacle at every
  step, saving an animated GIF and snapshots.
- **`scripts/ik_reliability_study.m`** — solves inverse kinematics for
  200 random, guaranteed-reachable targets and honestly reports the
  success rate, iteration counts, and failure cases.

## What we found (and fixed)

The first version of `inverse_kinematics.m` succeeded on 196/200
random targets (98.0%). Investigating the 4 failures showed the
Jacobian was **not** near-singular at those points (condition number
1.5-2.1, nowhere close to the thousands a real singularity would
show) — instead, the local, gradient-based solver was getting stuck
in a local dead end, purely because of where it started searching
from.

The standard, honest fix for this known limitation of local IK
methods: try a handful of different random starting points and keep
the best result (`inverse_kinematics_multistart.m`). This raised the
effective success rate to 199/200 (99.5%) — and the one remaining
"failure" misses the strict 1e-6 m tolerance by only 2 micrometers,
which is not a real failure in any practical sense.

## Getting started

```matlab
addpath(genpath(pwd))
runtests('tests')                    % 28 tests
scripts/animate_arm                  % 3D animation with collision check
scripts/ik_reliability_study          % 200-target reliability study
```

## Limitations

- Inverse kinematics solves for **position only** (not orientation) —
  sufficient for "reach this point," not for controlling the tool's
  approach angle.
- No joint limits are modeled; a real surgical arm would need those
  enforced both in the IK solver and the collision check.
- The example arm's DH parameters are illustrative (a 4-joint teaching
  model), not a copy of any specific commercial surgical robot.

## Roadmap

- Add orientation to the Jacobian/IK (full 6-DOF pose, not just
  position)
- Enforce joint limits during both IK and the collision-checked
  animation
- Cross-validate the from-scratch solver against MATLAB's Robotics
  System Toolbox (`rigidBodyTree` + `inverseKinematics`) as an
  independent reference implementation
