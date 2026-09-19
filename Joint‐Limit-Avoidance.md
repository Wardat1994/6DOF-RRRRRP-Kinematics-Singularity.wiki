# Joint-Limit Avoidance

## Overview

Joint-Limit Avoidance introduces a secondary optimization objective that attempts to keep the robot configuration away from mechanical joint boundaries while maintaining the primary Cartesian position-tracking task.

The RRRRRP manipulator contains:

```text
5 Revolute Joints
+
1 Prismatic Joint
```

The generalized configuration is:

```math
q_g =
\begin{bmatrix}
\theta_1 \\
\theta_2 \\
\theta_3 \\
\theta_4 \\
\theta_5 \\
d_6
\end{bmatrix}
```

The Joint-Limit Avoidance controller works together with Adaptive Damped Least Squares.

---

# Motivation

A basic inverse-kinematics solver can produce a valid Cartesian solution while driving one or more joints close to their physical limits.

This can lead to:

- Reduced future mobility
- Poor redundancy utilization
- Joint saturation
- Limited trajectory flexibility
- Difficulty avoiding singularities
- Difficulty satisfying future obstacle constraints

Therefore, reaching the Cartesian target alone is not sufficient.

The controller should also maintain a safe internal robot configuration.

---

# Physical Joint Limits

The revolute-joint limits are:

| Joint | Minimum | Maximum |
|---|---:|---:|
| J1 | -180° | +180° |
| J2 | -90° | +90° |
| J3 | -90° | +90° |
| J4 | -90° | +90° |
| J5 | -90° | +90° |

The prismatic joint satisfies:

```math
0.03
\leq
d_6
\leq
0.48
```

---

# Generalized Joint Limits

The minimum generalized vector can be represented as:

```math
q_{\min}
=
\begin{bmatrix}
-\pi \\
-\pi/2 \\
-\pi/2 \\
-\pi/2 \\
-\pi/2 \\
0.03
\end{bmatrix}
```

and the maximum vector as:

```math
q_{\max}
=
\begin{bmatrix}
\pi \\
\pi/2 \\
\pi/2 \\
\pi/2 \\
\pi/2 \\
0.48
\end{bmatrix}
```

---

# Joint Center

For every generalized coordinate, the center of its valid range is:

```math
q_c
=
\frac{
q_{\max}+q_{\min}
}{2}
```

The half-range is:

```math
r
=
\frac{
q_{\max}-q_{\min}
}{2}
```

These quantities allow coordinates with different physical ranges to be normalized.

---

# Normalized Joint Position

The project defines a normalized joint position:

```math
\bar{q}_i
=
\frac{
q_i-q_{c,i}
}{
r_i
}
```

This produces:

```text
q_bar = 0
→ joint at the center
```

```text
q_bar = +1
→ upper joint limit
```

```text
q_bar = -1
→ lower joint limit
```

Therefore:

```math
|\bar{q}_i|
```

provides a convenient measure of joint-limit proximity.

---

# Joint-Limit Margin

The normalized safety margin for each coordinate is:

```math
m_i
=
1-
|\bar{q}_i|
```

The overall robot joint-limit margin is:

```math
m
=
\min_i
\left(
1-
|\bar{q}_i|
\right)
```

Interpretation:

```text
margin = 1
→ configuration centered in all coordinates
```

```text
margin → 0
→ at least one joint approaches a physical limit
```

```text
margin = 0
→ at least one joint reaches a limit
```

---

# Joint-Limit Activation Threshold

Joint-limit avoidance should not strongly modify robot motion when all joints are comfortably inside their ranges.

The project therefore uses an activation threshold.

Current default:

```text
activation_threshold = 0.80
```

This means avoidance begins when:

```math
|\bar{q}_i| > 0.80
```

for at least one generalized coordinate.

---

# Safe Region

The normalized safe region is approximately:

```math
|\bar{q}_i|
\leq
0.80
```

Inside this region:

```text
Joint-limit penalty = 0
```

Outside this region:

```text
Joint-limit penalty increases
```

---

# Joint-Limit Cost

The project implements a quadratic cost that becomes active only when a coordinate exceeds the activation threshold.

Conceptually:

```math
C_i =
\begin{cases}
0,
&
|\bar{q}_i|
\leq
a
\\
\left(
\frac{
|\bar{q}_i|-a
}{
1-a
}
\right)^2,
&
|\bar{q}_i|>a
\end{cases}
```

where:

```math
a
```

is the activation threshold.

The configuration cost increases as the robot approaches a joint boundary.

---

# Interpretation of the Cost

The cost behaves approximately as:

```text
Joint near center
        ↓
Cost = 0

Joint enters warning region
        ↓
Cost starts increasing

Joint approaches limit
        ↓
High cost
```

This allows the controller to react before hard clipping becomes necessary.

---

# Avoidance Direction

The controller calculates a generalized direction that points away from active joint boundaries.

Conceptually:

```math
g_l
=
-\nabla C(q)
```

The direction therefore attempts to decrease the joint-limit cost.

For a joint close to its upper boundary:

```text
Avoidance direction
→ toward smaller joint values
```

For a joint close to its lower boundary:

```text
Avoidance direction
→ toward larger joint values
```

---

# Normalized Coordinates

Using normalized coordinates is particularly important because the generalized vector contains mixed units:

```text
theta1 ... theta5
→ radians
```

and:

```text
d6
→ meters
```

Normalization reduces the direct influence of the different numerical ranges when evaluating joint-limit proximity.

---

# Primary Cartesian Task

The primary task remains Cartesian position tracking.

The Cartesian error is:

```math
e
=
p_d-p_e
```

Adaptive DLS calculates:

```math
\Delta q_{\text{primary}}
=
\alpha
J_\lambda^\#
e
```

where:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

---

# Secondary Joint-Limit Task

The Joint-Limit Avoidance correction is projected through the damped task-priority projector:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

The secondary correction becomes:

```math
\Delta q_l
=
k_l
N_\lambda
g_l
```

where:

```math
k_l
```

is the Joint-Limit Avoidance gain.

---

# Complete Controller

The generalized correction is:

```math
\Delta q
=
\Delta q_{\text{primary}}
+
\Delta q_l
```

or:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
+
k_l
\left(
I-J_\lambda^\#J_v
\right)
g_l
```

This creates a two-level controller:

```text
Primary Objective
↓
Cartesian Position Tracking

Secondary Objective
↓
Joint-Limit Avoidance
```

---

# Damped Projection Note

Because the controller uses a damped pseudoinverse:

```math
J_\lambda^\#
```

the matrix:

```math
I-J_\lambda^\#J_v
```

is a damped task-priority projector rather than an exact Moore–Penrose null-space projector.

Therefore, the secondary objective can slightly interact with the primary Cartesian task.

Cartesian tracking error is monitored during the complete solution.

---

# Python Implementation

Joint-Limit Avoidance is implemented in:

```text
src/joint_limit_avoidance.py
```

Important functions include:

```text
normalized_joint_position()
joint_limit_margin()
joint_limit_cost()
joint_limit_avoidance_direction()
joint_limit_avoidance_step()
solve_position_ik_with_joint_limit_avoidance()
```

---

# Normalized Joint Position Function

The function:

```python
normalized_joint_position(
    q,
    d6
)
```

converts all six generalized coordinates into normalized values.

The resulting vector is approximately bounded by:

```text
[-1, +1]
```

when the robot remains inside its physical limits.

---

# Margin Function

The function:

```python
joint_limit_margin(
    q,
    d6
)
```

returns the smallest normalized distance to any generalized-coordinate boundary.

This provides a simple scalar safety indicator.

---

# Cost Function

The function:

```python
joint_limit_cost(
    q,
    d6,
    activation_threshold=0.80
)
```

evaluates the joint-limit penalty.

When all normalized coordinates satisfy:

```math
|\bar{q}_i|
\leq
0.80
```

the cost is zero.

---

# Avoidance Direction Function

The function:

```python
joint_limit_avoidance_direction(
    q,
    d6,
    activation_threshold=0.80
)
```

constructs the generalized direction used to move active joints away from their boundaries.

---

# Single Avoidance Step

The function:

```python
joint_limit_avoidance_step()
```

combines:

```text
Forward Kinematics
+
Cartesian Error
+
Translational Jacobian
+
Adaptive DLS
+
Joint-Limit Cost
+
Joint-Limit Avoidance Direction
+
Damped Task-Priority Projection
```

---

# Complete Solver

The complete solver is:

```python
solve_position_ik_with_joint_limit_avoidance()
```

The solver records:

- Cartesian position
- Cartesian error
- Minimum singular value
- Adaptive damping
- Joint-limit margin
- Joint-limit cost
- Avoidance activity
- Joint configuration
- Prismatic displacement

---

# Experimental Configuration

A representative initial configuration was selected close to several joint limits:

```text
q_initial =
[170°, 82°, 78°, -82°, 80°]

d6_initial =
0.46 m
```

The Cartesian target was generated from the reference configuration:

```text
q_target =
[120°, 45°, 40°, -40°, 45°]

d6_target =
0.30 m
```

This produces a demanding joint-limit avoidance scenario.

---

# Experimental Result

For the Joint-Limit Avoidance controller:

```text
Converged:
True

Iterations:
27

Final Cartesian error:
6.16280361e-05 m

Final joint-limit margin:
0.26986513

Final joint-limit cost:
0

Maximum avoidance activity:
9.36051538e-03
```

The final cost:

```text
0
```

indicates that the final configuration moved outside the active joint-limit warning region for this experiment.

---

# Joint-Limit Margin Result

The margin comparison is stored in:

```text
results/joint_limit_margin_comparison.png
```

![Joint-Limit Margin Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/joint_limit_margin_comparison.png)

Higher margin values correspond to configurations farther from the closest physical joint boundary.

---

# Joint-Limit Cost Result

The cost comparison is stored in:

```text
results/joint_limit_cost_comparison.png
```

![Joint-Limit Cost Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/joint_limit_cost_comparison.png)

---

# Cartesian Error Result

The Cartesian convergence comparison is stored in:

```text
results/joint_limit_error_comparison.png
```

![Joint-Limit Error Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/joint_limit_error_comparison.png)

---

# Cartesian Path Result

The Cartesian path comparison is stored in:

```text
results/joint_limit_path_comparison.png
```

![Joint-Limit Path Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/joint_limit_path_comparison.png)

---

# Running the Demo

Run:

```bash
python examples/joint_limit_avoidance_demo.py
```

Generated results include:

```text
joint_limit_margin_comparison.png
joint_limit_cost_comparison.png
joint_limit_error_comparison.png
joint_limit_path_comparison.png
```

---

# Hard Limits vs Joint-Limit Avoidance

Hard clipping provides:

```text
Physical constraint enforcement
```

Joint-Limit Avoidance provides:

```text
Preventive configuration optimization
```

These are different mechanisms.

Hard clipping acts when a proposed update exceeds a physical limit.

Joint-Limit Avoidance attempts to modify the configuration before this occurs.

---

# Relationship to Singularity Avoidance

Both methods use robot redundancy.

Singularity Avoidance attempts to improve:

```math
\sigma_{\min}(J_v)
```

Joint-Limit Avoidance attempts to improve:

```math
m(q)
```

and reduce:

```math
C(q)
```

These objectives can cooperate or compete depending on the robot configuration.

---

# Multi-Objective Requirement

A complete redundancy-resolution framework must therefore consider both:

```text
Singularity Safety
+
Joint-Limit Safety
```

This motivated the development of the Multi-Objective IK controller.

---

# Joint-Limit Activation in Multi-Objective IK

The improved controller calculates a continuous activation level.

Conceptually:

```math
a_l
=
\operatorname{clip}
\left(
\frac{
r-a
}{
1-a
},
0,
1
\right)
```

where:

```math
r
=
\max_i
|\bar{q}_i|
```

and:

```math
a
```

is the activation threshold.

This means:

```text
Far from joint limits
→ activation ≈ 0
```

```text
Approaching joint limits
→ activation increases
```

```text
Very close to limit
→ activation → 1
```

---

# Adaptive Joint-Limit Gain

The Multi-Objective controller also strengthens the Joint-Limit Avoidance action as the configuration becomes more critical.

The effective gain increases with the activation level.

Conceptually:

```text
Low risk
→ small or zero correction

Moderate risk
→ stronger correction

High risk
→ maximum correction
```

This improves behavior near physical boundaries.

---

# Protected Safety Bounds

The later Multi-Objective controller adds another mechanism:

```text
Protected Joint Safety Bounds
```

These bounds create an internal region slightly inside the physical joint limits.

The current default safety margin is:

```text
5%
```

This provides a final safety layer in addition to the continuous Joint-Limit Avoidance objective.

---

# Testing

Joint-Limit Avoidance is tested in:

```text
tests/test_joint_limit_avoidance.py
```

The tests verify:

- Joint normalization
- Joint-limit margin
- Joint-limit cost
- Avoidance direction
- Finite numerical outputs
- Physical-limit compliance
- IK convergence
- Cartesian accuracy
- History consistency

Run:

```bash
python -m pytest tests/test_joint_limit_avoidance.py -v
```

---

# Development Sequence

The controller development sequence is:

```text
Damped Least Squares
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
```

---

# Main Source Files

```text
src/joint_limit_avoidance.py
src/adaptive_damping.py
src/jacobian.py
src/kinematics.py
src/multi_objective_ik.py
examples/joint_limit_avoidance_demo.py
tests/test_joint_limit_avoidance.py
```

---

# Related Wiki Pages

- [Damped Least Squares](Damped-Least-Squares)
- [Adaptive Damping](Adaptive-Damping)
- [Singularity Avoidance](Singularity-Avoidance)
- [Protected Joint Safety Margin](Protected-Joint-Safety-Margin)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)