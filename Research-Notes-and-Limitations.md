# Research Notes and Limitations

## Overview

This project is a research-oriented implementation of kinematic modeling, singularity analysis, inverse kinematics, and redundancy-resolution methods for a 6-joint RRRRRP serial manipulator.

The current implementation provides a strong numerical foundation, but several modeling assumptions and limitations must be clearly stated when interpreting the results.

This page documents the most important research notes, assumptions, and current limitations.

---

# Current Research Scope

The implemented research currently focuses primarily on:

```text
Kinematic Modeling
+
Cartesian Position Control
+
Singularity Analysis
+
Redundancy Resolution
+
Joint-Limit Avoidance
+
Multi-Objective Inverse Kinematics
```

The controller currently solves a three-dimensional Cartesian position task.

The task variable is:

```math
p_e
=
\begin{bmatrix}
x \\
y \\
z
\end{bmatrix}
```

The corresponding Jacobian is:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

---

# Position Control vs Full Pose Control

An important distinction must be maintained between:

```text
3D Cartesian Position Control
```

and:

```text
6D Cartesian Pose Control
```

The current inverse-kinematics controller primarily solves:

```math
p_d-p_e
```

for Cartesian position.

It does not currently impose a full orientation-tracking objective.

Therefore, the main controller should be interpreted as a:

```text
Redundant Cartesian Position Controller
```

rather than a complete six-dimensional pose controller.

---

# Six Joints Do Not Automatically Mean Full 6D Pose Control

The manipulator contains:

```text
6 generalized coordinates
```

but this alone does not prove that the robot can independently control all six Cartesian pose coordinates:

```text
x
y
z
roll
pitch
yaw
```

The actual Cartesian mobility depends on the geometric arrangement of the joint axes.

Therefore:

```text
Number of joints = 6
```

does not automatically imply:

```text
Full Cartesian rank = 6
```

---

# Geometric Jacobian Interpretation

The repository includes the geometric Jacobian:

```math
J_g
=
\begin{bmatrix}
J_v \\
J_\omega
\end{bmatrix}
```

with:

```math
J_g
\in
\mathbb{R}^{6\times6}
```

However, full geometric Jacobian rank results should be interpreted carefully.

The current position-control research is principally validated using:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

and therefore focuses on translational singularity behavior.

---

# Translational Singularity Definition

For the current Cartesian position task:

```math
\operatorname{rank}(J_v)=3
```

represents full translational rank.

A translational singularity occurs when:

```math
\operatorname{rank}(J_v)<3
```

The main singularity indicator used by the controller is:

```math
\sigma_{\min}(J_v)
```

---

# Full Geometric Singularity Analysis

The repository also contains full geometric singularity-analysis functionality.

However, before making strong conclusions about six-dimensional pose singularities, a more rigorous structural mobility analysis should be performed.

Future work should investigate:

- Maximum achievable rank of the geometric Jacobian
- Structural dependencies between joint axes
- Independent orientation degrees of freedom
- Geometric singularity manifolds
- Symbolic Jacobian structure

Until this analysis is completed, the most reliable controller interpretation remains based on the translational Jacobian.

---

# Manipulability Scope

The current manipulability measure is:

```math
w(q)
=
\sqrt{
\det
\left(
J_vJ_v^T
\right)
}
```

This is a translational manipulability measure.

Using Singular Value Decomposition:

```math
w(q)
=
\sigma_1
\sigma_2
\sigma_3
```

Therefore, the current manipulability results describe:

```text
Cartesian Translational Dexterity
```

rather than full six-dimensional pose manipulability.

---

# Numerical Workspace

The workspace is estimated using random joint-space sampling.

Therefore, the generated workspace is:

```text
A numerical approximation
```

and not:

```text
An exact analytical workspace boundary
```

The resulting workspace depends on:

- Number of samples
- Sampling distribution
- Random seed
- Joint limits
- Robot geometry

A denser sample generally produces a better visual approximation.

---

# Workspace Constraints

The current workspace generation considers robot joint limits.

It does not yet include:

- Obstacle geometry
- Link collisions
- Self-collision constraints
- Ground collision
- Orientation requirements
- Dynamic constraints

Therefore, a Cartesian point appearing in the sampled workspace does not necessarily imply that it is collision-free or suitable for every practical task.

---

# Negative Z Coordinates

The current workspace may contain positions with:

```math
z<0
```

relative to the selected base coordinate frame.

This is not automatically a modeling error.

The mathematical robot model currently does not impose a physical ground-plane constraint.

A future physical implementation may require an additional condition such as:

```math
z
\geq
z_{\text{ground}}
```

for selected robot links or the end-effector.

---

# Kinematic Model

The project currently uses the standard Denavit–Hartenberg convention.

Robot dimensions include:

```text
H  = 0.5 m
a2 = 1.0 m
a3 = 0.8 m
a4 = 0.6 m
```

The joint architecture is:

```text
R - R - R - R - R - P
```

The validity of all later numerical results depends directly on the correctness of this geometric model.

---

# Zero-Length Transformation Elements

Some consecutive joint frames may have coincident origins because specific DH parameters contain zero translation.

This is not necessarily an error.

For example, a joint may change orientation without producing translation between consecutive frame origins.

Robot visualization should therefore be interpreted using both:

```text
Frame Position
+
Frame Orientation
```

rather than position alone.

---

# Inverse Kinematics Is Numerical

The current inverse-kinematics algorithms are iterative numerical solvers.

They do not provide a closed-form analytical IK solution.

The solution therefore depends on:

- Initial joint configuration
- Target Cartesian position
- Step size
- Damping
- Maximum iterations
- Joint limits
- Secondary-task gains
- Numerical tolerance

Different initial configurations can potentially lead to different valid joint solutions.

---

# Local Nature of the Solver

The current DLS-based controller is fundamentally a local iterative method.

It does not guarantee:

```text
Global convergence
```

from every possible initial configuration.

Possible numerical outcomes include:

- Successful convergence
- Slow convergence
- Convergence to a different redundant solution
- Boundary interaction
- Failure to reach an unreachable target
- Maximum-iteration termination

---

# Reachability Check

The current inverse-kinematics solver does not perform a complete analytical reachability test before optimization.

Therefore, if a target is unreachable, the numerical solver may continue reducing the error until:

```text
Maximum iterations
```

or another constraint prevents further progress.

Future versions may include explicit target feasibility checks.

---

# Damped Least Squares

Damped Least Squares improves numerical robustness near singularities.

The pseudoinverse is:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

However, damping introduces a trade-off between:

```text
Numerical Stability
```

and:

```text
Tracking Accuracy
```

Large damping generally improves regularization but may reduce the aggressiveness of Cartesian correction.

---

# Adaptive Damping

Adaptive damping uses:

```math
\sigma_{\min}(J_v)
```

to modify:

```math
\lambda
```

The current damping law and thresholds are numerically selected controller parameters.

They are not yet derived from a formal optimal-control formulation.

Therefore, additional sensitivity analysis is desirable.

---

# Singularity Avoidance Gradient

The singularity-avoidance controller estimates:

```math
\nabla_q\sigma_{\min}
```

using central finite differences.

This has several implications.

The result depends on the selected perturbation:

```math
\varepsilon
```

If the perturbation is too small, numerical noise may increase.

If it is too large, the approximation may become less local.

---

# Mixed Physical Units

The generalized configuration contains:

```text
Revolute variables
→ radians

Prismatic variable
→ meters
```

Therefore, a generalized gradient such as:

```math
\nabla_q\sigma_{\min}
```

contains components associated with different physical units.

Direct Euclidean normalization of this vector is therefore unit-sensitive.

---

# Future Joint-Space Metric

A more rigorous implementation could introduce a generalized metric:

```math
W
```

to define a weighted joint-space norm.

For example:

```math
\|q\|_W
=
\sqrt{
q^TWq
}
```

This could reduce unit-scaling problems between revolute and prismatic coordinates.

Potential methods include:

- Weighted pseudoinverses
- Dimensionless generalized coordinates
- Characteristic length normalization
- Joint-space metric matrices

---

# Damped Task-Priority Projection

The current secondary-task projection is:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

Because:

```math
J_\lambda^\#
```

is damped, this is not an exact Moore–Penrose null-space projector.

Therefore:

```math
J_vN_\lambda
```

is not necessarily exactly zero.

Secondary objectives may therefore create a small interaction with the primary Cartesian task.

---

# Null-Space Terminology

For research precision, the current architecture is better described as:

```text
Damped Task-Priority Projection
```

rather than claiming an exact mathematical null-space projection in all cases.

The Cartesian error history is used to verify that the primary task remains adequately controlled.

---

# Joint-Limit Avoidance

Joint-Limit Avoidance is a soft optimization objective.

It attempts to move the robot away from joint boundaries.

It does not alone guarantee that the configuration will maintain a specific minimum safety margin.

This is why the Multi-Objective controller also uses explicit:

```text
Protected Joint Safety Bounds
```

---

# Protected Joint Safety Bounds

The current controller uses:

```text
safety_margin = 0.05
```

to define an internal protected joint region.

This means the controller normally restricts the generalized configuration to approximately:

```math
|\bar{q}_i|
\leq
0.95
```

for normalized coordinates.

---

# Protected Clipping

Protected joint safety is currently enforced using numerical clipping.

This provides a practical constraint mechanism but is not equivalent to solving a continuous constrained optimization problem.

Potential future alternatives include:

- Quadratic Programming
- Nonlinear Programming
- Control Barrier Functions
- Inequality-constrained IK
- Hierarchical constrained optimization

---

# Interaction Between Secondary Objectives

The current Multi-Objective controller combines:

```text
Singularity Avoidance
+
Joint-Limit Avoidance
```

The two objectives may not always request compatible joint motions.

For example:

```text
Singularity improvement
→ move Joint 3 positively
```

while:

```text
Joint-limit avoidance
→ move Joint 3 negatively
```

The resulting command depends on the relative gains and activation values.

---

# Current Secondary-Task Combination

The current controller adds the active secondary commands before projection.

Conceptually:

```math
u_s
+
u_l
```

This is simple and effective for the current experimental framework.

However, it does not provide strict priority between the secondary objectives.

---

# Future Hierarchical Optimization

A future controller may explicitly prioritize tasks.

For example:

```text
Priority 1
Cartesian Tracking

Priority 2
Collision Avoidance

Priority 3
Joint-Limit Avoidance

Priority 4
Singularity Optimization
```

Potential methods include:

- Hierarchical Quadratic Programming
- Stack of Tasks
- Recursive Null-Space Projection
- Lexicographic Optimization

---

# Controller Gains

Several controller parameters are currently selected experimentally.

Examples include:

```text
step_size
sigma_threshold
lambda_min
lambda_max
singularity_gain
joint_limit_gain
joint_limit_activation_threshold
joint_limit_max_multiplier
safety_margin
```

The current values produced successful results for the tested experiments.

However, they are not universally optimal.

---

# Parameter Sensitivity

Future experiments should investigate how performance changes when controller parameters vary.

Important metrics include:

- Convergence rate
- Final Cartesian error
- Minimum singular value
- Joint-limit margin
- Path length
- Secondary-task activity
- Computational cost

---

# Experimental Results Are Scenario-Specific

The current repository contains several strong numerical results.

For example, the Multi-Objective experiment converged in:

```text
33 iterations
```

compared with:

```text
155 iterations
```

for Adaptive DLS in the same tested scenario.

However, this does not prove that Multi-Objective IK will always require fewer iterations.

The result should always be reported as:

```text
For the evaluated scenario
```

rather than as a universal performance guarantee.

---

# No Global Optimality Claim

The Multi-Objective controller does not currently solve a formal global optimization problem.

Therefore, the result should not be described as:

```text
Globally optimal configuration
```

Instead, it is a locally generated configuration satisfying the implemented numerical objectives and constraints.

---

# Dynamics Are Not Yet Included

The current project is primarily kinematic.

The controller does not currently model:

- Link masses
- Centers of mass
- Inertia tensors
- Gravity
- Coriolis forces
- Centrifugal forces
- Motor torque
- Friction

Therefore, successful kinematic motion does not automatically guarantee dynamic feasibility.

---

# No Torque Constraints

Joint torque constraints are not currently considered.

Future dynamic analysis should verify:

```math
|\tau_i|
\leq
\tau_{i,\max}
```

for every actuator.

---

# Velocity Constraints

The original robot concept includes joint-velocity considerations.

However, the current iterative IK framework primarily limits numerical configuration increments rather than implementing a full time-dependent velocity-constrained optimizer.

A future controller should explicitly enforce:

```math
|\dot{q}_i|
\leq
\dot{q}_{i,\max}
```

---

# Acceleration Constraints

The current controller does not explicitly enforce:

```math
|\ddot{q}_i|
\leq
\ddot{q}_{i,\max}
```

Acceleration constraints will become important for realistic trajectory generation.

---

# Jerk Constraints

Jerk is also not currently optimized.

For smooth physical robotic motion, future trajectory planning may minimize:

```math
\frac{d^3q}{dt^3}
```

or Cartesian jerk.

---

# Obstacle Avoidance

Obstacle avoidance has not yet been integrated into the current Multi-Objective controller.

Therefore, current trajectories should not be interpreted as collision-free unless the environment is assumed to be obstacle-free.

Obstacle avoidance is the next major planned research stage.

---

# Self-Collision

The current project does not yet implement self-collision detection between robot links.

Future collision analysis should include:

- Link-link distance
- Link-base collision
- Joint-body geometry
- Minimum self-collision clearance

---

# Robot Geometry Representation

Current visualization primarily represents the robot using joint positions and connecting link segments.

A physical collision model will require more realistic geometry such as:

- Capsules
- Cylinders
- Bounding spheres
- Meshes

This will become important when obstacle avoidance is implemented.

---

# Real-Time Performance

The current implementation prioritizes:

```text
Research clarity
+
Numerical transparency
```

over highly optimized real-time execution.

Finite-difference gradients require multiple Jacobian evaluations per controller iteration.

This can increase computational cost.

---

# Future Performance Optimization

Possible optimizations include:

- Analytical gradients
- Automatic differentiation
- Vectorization
- Cached transformations
- Compiled numerical routines
- JAX
- Numba
- C++ implementation

Real-time performance should be benchmarked before hardware deployment.

---

# No Hardware Validation Yet

The current project has not yet been validated on a physical robot.

Therefore, current results do not include:

- Encoder error
- Mechanical backlash
- Calibration error
- Actuator saturation
- Sensor noise
- Communication delay
- Real-time scheduling
- Structural flexibility

Hardware validation is an important future stage.

---

# Numerical Precision

The current Python implementation uses standard floating-point numerical calculations.

Near exact singularities or highly ill-conditioned configurations, results can be sensitive to numerical precision.

SVD-based metrics are therefore generally preferred over direct determinant-based interpretation.

---

# Determinant-Based Singularity Tests

For square Jacobians, determinant-based tests are sometimes used.

However:

```math
\det(J)
```

can be numerically sensitive.

Furthermore, the current principal task Jacobian:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

is not square.

Therefore, the current translational analysis relies on:

```text
Rank
+
Singular Values
+
sigma_min
+
Manipulability
```

---

# MATLAB Validation Is Pending

Independent MATLAB validation is planned.

Future comparisons should include:

```text
Python FK
vs
MATLAB FK
```

```text
Python Jacobian
vs
MATLAB Jacobian
```

and potentially:

```text
Custom implementation
vs
MATLAB Robotics Toolbox
```

This will provide an additional independent validation layer.

---

# Reproducibility

The project includes:

- Version-controlled source code
- Automated tests
- Example scripts
- Stored figures
- GitHub Actions
- Wiki documentation

However, high-quality research reproducibility also requires explicit recording of:

- Exact controller parameters
- Random seeds
- Initial configurations
- Target configurations
- Software version
- Git commit hash

---

# Recommended Reporting Language

When presenting current results, use precise statements such as:

```text
"The controller converged for the evaluated numerical scenario."
```

or:

```text
"The Multi-Objective controller achieved a larger final joint-limit margin in this experiment."
```

Avoid unsupported universal claims such as:

```text
"The proposed method is always better."
```

or:

```text
"The controller guarantees global convergence."
```

---

# Current Strengths

Despite the current limitations, the project already includes several strong research components:

```text
Validated Forward Kinematics
+
Analytical Jacobian
+
Finite-Difference Jacobian Validation
+
SVD-Based Singularity Metrics
+
Damped Least Squares
+
Adaptive Damping
+
Singularity Avoidance
+
Joint-Limit Avoidance
+
Protected Joint Safety Bounds
+
Multi-Objective IK
+
Automated Testing
+
Continuous Integration
```

This provides a solid foundation for more advanced constrained robotic control research.

---

# Recommended Next Research Stages

The most logical future progression is:

```text
1. Obstacle Avoidance

2. Collision Geometry

3. Multi-Objective Integration

4. Large-Scale Benchmarking

5. MATLAB Validation

6. Velocity and Acceleration Constraints

7. Hierarchical Optimization

8. Dynamic Modeling

9. Hardware Validation
```

---

# Related Wiki Pages

- [Robot Architecture](Robot-Architecture)
- [Jacobian Derivation](Jacobian-Derivation)
- [Singularity Analysis](Singularity-Analysis)
- [Adaptive Damping](Adaptive-Damping)
- [Singularity Avoidance](Singularity-Avoidance)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Protected Joint Safety Margin](Protected-Joint-Safety-Margin)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Testing and Validation](Testing-and-Validation)
- [Obstacle Avoidance](Obstacle-Avoidance)
- [MATLAB Validation](MATLAB-Validation)