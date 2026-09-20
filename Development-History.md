# Development History

## Overview

This page documents the development progression of the **6-Joint RRRRRP Robotic Manipulator** research project.

The project has been developed incrementally, beginning with the robot geometric model and progressing toward a redundant Multi-Objective Inverse Kinematics controller.

The development philosophy has been:

```text
Model
↓
Validate
↓
Analyze
↓
Control
↓
Add Constraints
↓
Integrate Objectives
↓
Test
↓
Document
```

Each major research stage was implemented and tested before the next stage was introduced.

---

# Stage 1 — Robot Geometry Definition

The first stage established the physical and mathematical structure of the manipulator.

Robot architecture:

```text
R - R - R - R - R - P
```

The robot contains:

```text
5 Revolute Joints
+
1 Prismatic Joint
```

Geometric parameters:

```text
H  = 0.5 m
a2 = 1.0 m
a3 = 0.8 m
a4 = 0.6 m
```

The final prismatic joint uses:

```text
d6
```

as its generalized coordinate.

---

# Stage 2 — Denavit–Hartenberg Model

The next step was to define the robot using the standard Denavit–Hartenberg convention.

The implemented DH chain is:

```text
J1: a = 0,  alpha = +pi/2, d = H,  theta = theta1
J2: a = a2, alpha = 0,     d = 0,  theta = theta2
J3: a = a3, alpha = 0,     d = 0,  theta = theta3
J4: a = a4, alpha = 0,     d = 0,  theta = theta4
J5: a = 0,  alpha = -pi/2, d = 0,  theta = theta5
J6: a = 0,  alpha = 0,     d = d6, theta = 0
```

This provided the mathematical foundation for the complete project.

---

# Stage 3 — Forward Kinematics

Forward kinematics was implemented in:

```text
src/kinematics.py
```

The module introduced:

```text
dh_matrix()
forward_kinematics()
get_joint_positions()
get_end_effector_pose()
validate_rotation_matrix()
```

The complete transformation is:

```math
{}^0T_6
=
{}^0T_1
{}^1T_2
{}^2T_3
{}^3T_4
{}^4T_5
{}^5T_6
```

This stage established the ability to calculate the Cartesian end-effector pose from the robot joint configuration.

---

# Stage 4 — 3D Robot Visualization

The robot geometry was then visualized in three dimensions.

Implementation:

```text
src/visualization.py
```

Demo:

```text
examples/visualization_demo.py
```

Result:

```text
results/robot_configuration.png
```

![Robot Configuration](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/robot_configuration.png)

This stage provided a visual check of the implemented kinematic chain.

---

# Stage 5 — Workspace Analysis

The next development stage introduced numerical reachable-workspace estimation.

Implementation:

```text
src/workspace.py
```

The workspace generator:

```text
Samples valid joint configurations
        ↓
Calculates forward kinematics
        ↓
Extracts end-effector positions
        ↓
Builds a 3D Cartesian point cloud
```

Result:

```text
results/workspace.png
```

![Workspace](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/workspace.png)

---

# Stage 6 — Jacobian Modeling

Differential kinematics was introduced through:

```text
src/jacobian.py
```

The implementation includes:

```text
Translational Jacobian
Angular Jacobian
Geometric Jacobian
Frame origins and axes
Jacobian information
```

The translational Jacobian is:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

and became the principal matrix used by the Cartesian position-control algorithms.

---

# Stage 7 — Numerical Jacobian Validation

The analytical translational Jacobian was independently validated using central finite differences.

For generalized coordinate `q_i`:

```math
\frac{\partial p_e}{\partial q_i}
\approx
\frac{
p_e(q_i+\varepsilon)
-
p_e(q_i-\varepsilon)
}{
2\varepsilon
}
```

The analytical and numerical Jacobian columns were compared.

This was an important validation stage before developing inverse kinematics.

---

# Stage 8 — Singularity Analysis

Singularity-analysis functionality was introduced in:

```text
src/singularity.py
```

The project evaluates:

```text
Jacobian rank
Singular values
Minimum singular value
Condition-related metrics
Manipulability
```

For the current Cartesian position task, the principal singularity metric became:

```math
\sigma_{\min}(J_v)
```

---

# Stage 9 — Translational Manipulability

The project implemented the translational manipulability measure:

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

which is equivalent to:

```math
w(q)
=
\sigma_1\sigma_2\sigma_3
```

for the translational Jacobian.

This provided an additional measure of local Cartesian dexterity.

---

# Stage 10 — Trajectory Generation

Joint-space trajectory generation was implemented in:

```text
src/trajectory.py
```

The robot configuration is interpolated between start and final states.

Forward kinematics is evaluated along the trajectory to produce the Cartesian end-effector path.

Demo:

```text
examples/trajectory_demo.py
```

Result:

```text
results/trajectory_3d.png
```

---

# Stage 11 — Trajectory Analysis

The trajectory framework was extended to calculate:

```text
Cartesian position history
Cartesian speed
Translational manipulability
Minimum singular value
Trajectory length
```

Demo:

```text
examples/trajectory_analysis_demo.py
```

Generated results include:

```text
trajectory_xyz_vs_time.png
trajectory_speed.png
trajectory_manipulability.png
trajectory_sigma_min.png
```

---

# Stage 12 — Damped Least Squares Inverse Kinematics

The first iterative inverse-kinematics controller was implemented in:

```text
src/inverse_kinematics.py
```

The DLS pseudoinverse is:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

The Cartesian correction is:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
```

where:

```math
e=p_d-p_e
```

This established the basic Cartesian position-control framework.

---

# Stage 13 — Adaptive Damping

Fixed damping was then extended using an adaptive strategy.

Implementation:

```text
src/adaptive_damping.py
```

The damping coefficient became dependent on:

```math
\sigma_{\min}(J_v)
```

Conceptually:

```text
Far from singularity
→ small damping

Near singularity
→ larger damping
```

This improved numerical regularization near poorly conditioned configurations.

---

# Stage 14 — Singularity Avoidance

The project was then extended from singularity stabilization to active singularity avoidance.

Implementation:

```text
src/singularity_avoidance.py
```

The controller estimates:

```math
\nabla_q\sigma_{\min}
```

and uses the gradient as a secondary generalized-joint-space objective.

The controller structure became:

```text
Adaptive DLS Cartesian Tracking
+
Singularity Avoidance
```

---

# Stage 15 — Damped Task-Priority Projection

Secondary objectives were integrated using:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

Because the pseudoinverse is damped, this operator is interpreted as a:

```text
Damped Task-Priority Projector
```

rather than an exact Moore–Penrose null-space projector.

This terminology became an important part of the project documentation.

---

# Stage 16 — Singularity-Avoidance Experiment

A near-singular initial configuration was used to compare:

```text
Adaptive DLS
```

against:

```text
Adaptive DLS + Singularity Avoidance
```

Initial minimum singular value:

```text
1.93697243e-05
```

Adaptive DLS result:

```text
Converged: True
Iterations: 155
Final Cartesian error: 9.66617368e-05 m
Final sigma_min: 9.79932361e-01
```

Singularity Avoidance result:

```text
Converged: True
Iterations: 33
Final Cartesian error: 9.63488618e-05 m
Final sigma_min: 9.94639769e-01
```

These results apply to the tested numerical scenario.

---

# Stage 17 — Joint-Limit Avoidance

The next major development introduced explicit Joint-Limit Avoidance.

Implementation:

```text
src/joint_limit_avoidance.py
```

The module introduced:

```text
Normalized joint coordinates
Joint-limit margin
Joint-limit cost
Joint-limit avoidance direction
Projected secondary motion
```

The normalized generalized coordinate is:

```math
\bar{q}_i
=
\frac{
q_i-q_{c,i}
}{
r_i
}
```

---

# Stage 18 — Joint-Limit Activation

Joint-Limit Avoidance was designed to become active only when the robot approaches the joint boundaries.

The current warning threshold is approximately:

```text
80% of normalized joint range
```

This prevents unnecessary avoidance motion when the robot remains comfortably inside the joint ranges.

---

# Stage 19 — Joint-Limit Experiment

A demanding joint configuration was selected:

```text
[170°, 82°, 78°, -82°, 80°]
```

with:

```text
d6 = 0.46 m
```

The Joint-Limit Avoidance solver produced:

```text
Converged: True
Iterations: 27
Final Cartesian error: 6.16280361e-05 m
Final joint-limit margin: 0.26986513
Final joint-limit cost: 0
```

for that experiment.

---

# Stage 20 — Multi-Objective IK Integration

The individual control components were then integrated into:

```text
src/multi_objective_ik.py
```

The controller combines:

```text
Adaptive DLS
+
Activated Singularity Avoidance
+
Activated Joint-Limit Avoidance
```

The general controller is:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
+
N_\lambda
\left(
u_s+u_l
\right)
```

where:

```text
u_s
→ singularity objective

u_l
→ joint-limit objective
```

---

# Stage 21 — Activated Singularity Avoidance

The standalone singularity objective was improved by introducing an activation function.

The singularity objective becomes inactive when the robot is already sufficiently far from singularity.

This reduces unnecessary secondary motion and competition between objectives.

---

# Stage 22 — Adaptive Joint-Limit Avoidance Strength

The Multi-Objective controller increases the strength of the Joint-Limit Avoidance term as the joint-limit risk becomes more critical.

This provides:

```text
Small correction at low risk
        ↓
Increasing correction near limits
```

The controller also supports a maximum gain multiplier.

---

# Stage 23 — Protected Joint Safety Bounds

A protected internal joint region was introduced.

Current default:

```text
safety_margin = 0.05
```

The protected region is approximately:

```math
|\bar{q}_i|
\leq
0.95
```

This provides an explicit constraint mechanism in addition to the soft Joint-Limit Avoidance objective.

---

# Stage 24 — Multi-Objective Comparison

The integrated controller was compared against:

```text
Adaptive DLS
Singularity Avoidance
Joint-Limit Avoidance
Multi-Objective IK
```

The common initial conditions included:

```text
Initial sigma_min:
1.93697243e-05

Initial joint-limit margin:
0.06800000

Initial joint-limit cost:
0.28773800
```

---

# Multi-Objective Result

For the evaluated scenario:

```text
Converged:
True

Iterations:
33

Final Cartesian error:
7.18180001e-05 m

Final sigma_min:
1.01351868

Final joint-limit margin:
0.13176671

Final joint-limit cost:
0.05972685
```

Measured secondary activity:

```text
Maximum singularity activity:
4.99903151e-03

Maximum joint-limit activity:
1.50000000e-02

Maximum projected secondary activity:
1.47972816e-02
```

---

# Stage 25 — Automated Testing

Automated tests were created for the major project modules.

Current test suite:

```text
test_kinematics.py
test_jacobian.py
test_singularity.py
test_trajectory.py
test_inverse_kinematics.py
test_adaptive_damping.py
test_singularity_avoidance.py
test_joint_limit_avoidance.py
test_multi_objective_ik.py
```

The complete test suite can be executed using:

```bash
python -m pytest tests -v
```

---

# Stage 26 — Continuous Integration

GitHub Actions was added through:

```text
.github/workflows/python-tests.yml
```

The workflow:

```text
Checks out the repository
        ↓
Sets up Python 3.12
        ↓
Installs dependencies
        ↓
Runs the complete Pytest suite
```

This provides automatic regression testing.

---

# Stage 27 — Scientific Documentation

The repository documentation was expanded to clearly distinguish:

```text
Translational Cartesian Position Control
```

from:

```text
Full 6D Cartesian Pose Control
```

The current principal controller uses:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

This modeling distinction is now explicitly documented.

---

# Stage 28 — GitHub Wiki

The project documentation was further expanded into a structured GitHub Wiki.

The Wiki now documents:

```text
Robot Architecture
Denavit–Hartenberg Model
Forward Kinematics
Workspace Analysis
Jacobian Derivation
Singularity Analysis
Trajectory Analysis
Damped Least Squares
Adaptive Damping
Singularity Avoidance
Joint-Limit Avoidance
Protected Joint Safety Margin
Multi-Objective IK
Experimental Results
Testing and Validation
Software Architecture
Installation and Usage
Research Notes and Limitations
Obstacle Avoidance
MATLAB Validation
Publications and Citation
Development History
```

This separates detailed scientific documentation from the main README.

---

# Current Development Stage

Currently implemented:

```text
✅ Robot Geometry
✅ DH Modeling
✅ Forward Kinematics
✅ 3D Visualization
✅ Workspace Analysis
✅ Jacobian Modeling
✅ Numerical Jacobian Validation
✅ Translational Singularity Analysis
✅ Trajectory Analysis
✅ Damped Least Squares IK
✅ Adaptive Damping
✅ Singularity Avoidance
✅ Joint-Limit Avoidance
✅ Protected Joint Safety Bounds
✅ Multi-Objective IK
✅ Automated Tests
✅ GitHub Actions
✅ Technical Documentation
```

---

# Next Major Stage

The next planned technical development is:

```text
Obstacle Avoidance
```

The goal is to extend:

```math
u_{\text{secondary}}
=
u_s+u_l
```

into:

```math
u_{\text{secondary}}
=
u_s+u_l+u_o
```

where:

```text
u_o
```

represents the future obstacle-avoidance objective.

---

# Planned Obstacle-Avoidance Development

The proposed progression is:

```text
Stage 1
Single spherical obstacle

Stage 2
End-effector obstacle avoidance

Stage 3
Robot-link obstacle distance

Stage 4
Multiple obstacles

Stage 5
Integration with Multi-Objective IK

Stage 6
Collision-aware testing

Stage 7
Advanced planning and optimization
```

---

# Additional Planned Development

Future research also includes:

```text
MATLAB Validation
Robotics Toolbox Comparison
Large-Scale Controller Benchmarking
Velocity Constraints
Acceleration Constraints
Hierarchical Optimization
Dynamic Modeling
Hardware Validation
```

---

# Research Progression

The complete project progression can be summarized as:

```text
Robot Geometry
        ↓
DH Modeling
        ↓
Forward Kinematics
        ↓
Visualization
        ↓
Workspace
        ↓
Jacobian
        ↓
Singularity Analysis
        ↓
Trajectory Analysis
        ↓
DLS Inverse Kinematics
        ↓
Adaptive Damping
        ↓
Singularity Avoidance
        ↓
Joint-Limit Avoidance
        ↓
Protected Joint Safety
        ↓
Multi-Objective IK
        ↓
Obstacle Avoidance
        ↓
Advanced Constraint-Aware Motion Planning
```

---

# Development Principle

Future additions should continue to follow the same research workflow:

```text
Mathematical Formulation
        ↓
Implementation
        ↓
Independent Validation
        ↓
Automated Testing
        ↓
Demonstration
        ↓
Experimental Results
        ↓
Documentation
```

This keeps the project scientifically traceable and reproducible.

---

# Related Wiki Pages

- [Home](Home)
- [Software Architecture](Software-Architecture)
- [Testing and Validation](Testing-and-Validation)
- [Experimental Results](Experimental-Results)
- [Research Notes and Limitations](Research-Notes-and-Limitations)
- [Obstacle Avoidance](Obstacle-Avoidance)
- [MATLAB Validation](MATLAB-Validation)
- [Publications and Citation](Publications-and-Citation)