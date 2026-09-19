# Damped Least Squares

## Overview

Damped Least Squares (DLS) is used in this project to solve the Cartesian position inverse-kinematics problem while improving numerical robustness near singular configurations.

The current inverse-kinematics task is based on the translational Jacobian:

```math
J_v \in \mathbb{R}^{3\times6}
```

The Cartesian position error is defined as:

```math
e
=
p_d-p_e
```

where:

- `p_d` is the desired end-effector position
- `p_e` is the current end-effector position

The goal of the controller is to reduce:

```math
\|e\|
```

until it becomes smaller than a specified tolerance.

---

# Why Damped Least Squares Is Needed

A standard pseudoinverse can become numerically unstable when the manipulator approaches a singular configuration.

Near singularity:

```math
\sigma_{\min}
\rightarrow
0
```

and the ordinary inverse problem can generate excessively large generalized joint corrections.

This can produce:

- Large joint motion
- Numerical instability
- Slow convergence
- Oscillation
- Poor behavior near singularities

Damped Least Squares reduces this problem by adding a regularization term.

---

# Standard DLS Pseudoinverse

For the translational Jacobian:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

the Damped Least Squares pseudoinverse is:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

where:

- `Jv` is the translational Jacobian
- `λ` is the damping coefficient
- `I` is the identity matrix

The matrix:

```math
J_vJ_v^T
```

has dimensions:

```math
3\times3
```

Therefore, the matrix inversion required by DLS is performed in Cartesian task space.

---

# Joint Correction

The Cartesian error is converted into generalized joint motion using:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
```

where:

- `Δq` is the generalized joint correction
- `α` is the step-size parameter
- `e` is the Cartesian position error

The generalized correction contains:

```math
\Delta q
=
\begin{bmatrix}
\Delta\theta_1 \\
\Delta\theta_2 \\
\Delta\theta_3 \\
\Delta\theta_4 \\
\Delta\theta_5 \\
\Delta d_6
\end{bmatrix}
```

---

# Iterative Inverse Kinematics

The DLS solver operates iteratively.

The general loop is:

```text
Initial Joint Configuration
        ↓
Forward Kinematics
        ↓
Current End-Effector Position
        ↓
Cartesian Position Error
        ↓
Translational Jacobian
        ↓
DLS Pseudoinverse
        ↓
Joint Correction
        ↓
Updated Joint Configuration
        ↓
Repeat Until Converged
```

---

# Cartesian Error

At each iteration:

```math
e_k
=
p_d-p_{e,k}
```

The error magnitude is:

```math
\|e_k\|
=
\sqrt{
e_x^2+e_y^2+e_z^2
}
```

The solver is considered converged when:

```math
\|e_k\|
\leq
\varepsilon
```

where:

```math
\varepsilon
```

is the Cartesian position tolerance.

---

# Joint Update

For iteration `k`, the generalized correction is:

```math
\Delta q_k
=
\alpha
J_{\lambda,k}^{\#}
e_k
```

The five revolute joints are updated as:

```math
q_{k+1}
=
q_k
+
\Delta q_{k,1:5}
```

The prismatic joint is updated as:

```math
d_{6,k+1}
=
d_{6,k}
+
\Delta q_{k,6}
```

---

# Joint Limits

After each generalized joint update, the physical joint limits are enforced.

For Joint 1:

```math
-\pi
\leq
\theta_1
\leq
\pi
```

For Joints 2–5:

```math
-\frac{\pi}{2}
\leq
\theta_i
\leq
\frac{\pi}{2}
```

For the prismatic joint:

```math
0.03
\leq
d_6
\leq
0.48
```

The basic DLS solver uses hard clipping to keep the solution within these limits.

Later modules improve this behavior using explicit joint-limit avoidance.

---

# Damping Parameter

The damping coefficient:

```math
\lambda
```

controls the trade-off between accuracy and numerical robustness.

A small damping value makes the solution closer to the ordinary pseudoinverse.

A larger damping value increases numerical stability near singularities.

Conceptually:

```text
Small lambda
      ↓
Higher accuracy
Lower regularization

Large lambda
      ↓
Higher stability
More regularization
```

---

# Fixed Damping

The basic inverse-kinematics solver uses a fixed damping coefficient.

Conceptually:

```math
\lambda
=
\text{constant}
```

For example:

```text
lambda = 0.05
```

The same damping level is used regardless of whether the robot is:

- Near singularity
- Far from singularity

This is simple and robust, but it may not be optimal.

---

# Limitation of Fixed Damping

A fixed value creates a compromise.

If damping is too small:

```text
Near singularity
→ insufficient regularization
```

If damping is too large:

```text
Far from singularity
→ unnecessarily slow convergence
```

This limitation motivated the implementation of Adaptive Damping.

---

# Python Implementation

The basic Damped Least Squares inverse-kinematics implementation is located in:

```text
src/inverse_kinematics.py
```

The main functions include:

```text
damped_least_squares_pseudoinverse()
inverse_kinematics_step()
solve_position_ik()
```

---

# DLS Pseudoinverse Function

The function:

```python
damped_least_squares_pseudoinverse(
    J,
    damping
)
```

implements:

```math
J_\lambda^\#
=
J^T
\left(
JJ^T+\lambda^2I
\right)^{-1}
```

The result has dimensions:

```math
6\times3
```

for the current translational task.

---

# Single IK Step

The function:

```python
inverse_kinematics_step()
```

performs one DLS correction.

It calculates:

```text
Current position
Cartesian error
Translational Jacobian
DLS pseudoinverse
Generalized correction
Updated revolute joints
Updated prismatic joint
Joint-limit clipping
```

---

# Complete IK Solver

The function:

```python
solve_position_ik()
```

repeats the DLS update until either:

```text
Cartesian error <= tolerance
```

or:

```text
Maximum iteration count reached
```

The solver stores:

- Position history
- Error history
- Joint history
- Prismatic-joint history
- Final position
- Final error
- Convergence state
- Iteration count

---

# Example Usage

A target Cartesian position can be solved using:

```python
result = solve_position_ik(
    target_position=target_position,
    q_initial=q_initial,
    d6_initial=d6_initial,
    damping=0.05,
    step_size=0.5,
    tolerance=1e-4,
    max_iterations=1000
)
```

Important outputs include:

```python
result["q"]
result["d6"]
result["final_position"]
result["final_error"]
result["converged"]
result["iterations"]
```

---

# Inverse Kinematics Demo

Run:

```bash
python examples/inverse_kinematics_demo.py
```

The example produces:

```text
results/inverse_kinematics_path.png
results/inverse_kinematics_error.png
```

---

# Cartesian Path Result

![Inverse Kinematics Path](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/inverse_kinematics_path.png)

This plot shows the Cartesian path followed by the end-effector during the iterative inverse-kinematics solution.

---

# Error Convergence Result

![Inverse Kinematics Error](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/inverse_kinematics_error.png)

The error plot shows how:

```math
\|e_k\|
```

decreases during the iterative process.

---

# Relationship to Singular Values

The stability of the inverse-kinematics problem depends strongly on the singular values of the translational Jacobian.

When:

```math
\sigma_{\min}
```

becomes very small, the ordinary pseudoinverse becomes sensitive.

DLS reduces this sensitivity by adding:

```math
\lambda^2I
```

to the task-space matrix.

---

# DLS Interpretation Through SVD

If:

```math
J_v
=
U\Sigma V^T
```

then ordinary pseudoinverse behavior depends on terms proportional to:

```math
\frac{1}{\sigma_i}
```

Near a singularity:

```math
\sigma_i
\rightarrow
0
```

and these terms become very large.

DLS replaces the singular-value contribution conceptually with:

```math
\frac{
\sigma_i
}{
\sigma_i^2+\lambda^2
}
```

This prevents unbounded amplification.

---

# Effect Near Singularity

For:

```math
\sigma_i
\gg
\lambda
```

the DLS behavior approaches the ordinary pseudoinverse.

For:

```math
\sigma_i
\rightarrow
0
```

the contribution remains bounded because of the damping term.

This is the main numerical advantage of DLS.

---

# Relationship to Adaptive Damping

The basic DLS method uses:

```math
\lambda=\text{constant}
```

The Adaptive Damping module instead uses:

```math
\lambda
=
f(\sigma_{\min})
```

This allows:

```text
Near singularity
→ larger damping

Away from singularity
→ smaller damping
```

This improves the balance between convergence speed and robustness.

---

# Relationship to Singularity Avoidance

DLS regularizes the inverse problem but does not actively move the robot away from singular configurations.

Therefore:

```text
DLS
=
Numerical stabilization
```

while:

```text
Singularity Avoidance
=
Configuration optimization
```

The project combines both methods.

---

# Relationship to Joint-Limit Avoidance

The basic DLS solver uses hard joint-limit clipping.

This means a joint can reach its limit and then simply be constrained numerically.

The Joint-Limit Avoidance module improves this by introducing a secondary objective that attempts to move the configuration away from joint boundaries before they are reached.

---

# Relationship to Multi-Objective IK

The Multi-Objective IK controller uses Adaptive DLS as its primary Cartesian task solver.

Conceptually:

```math
\Delta q
=
J_\lambda^\#e
+
\Delta q_{\text{secondary}}
```

The first term provides Cartesian tracking.

The secondary term is used for:

- Singularity avoidance
- Joint-limit avoidance
- Future obstacle avoidance

---

# Primary Task Priority

In the current architecture:

```text
Primary Task:
Cartesian Position Tracking
```

is solved using DLS.

Secondary tasks are then projected through:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

This creates a task-priority structure.

---

# Testing

DLS inverse kinematics is tested in:

```text
tests/test_inverse_kinematics.py
```

The tests include:

- Pseudoinverse dimensions
- Finite numerical outputs
- Solver convergence
- Cartesian target accuracy
- Joint-limit compliance
- Error reduction
- History consistency

Run:

```bash
python -m pytest tests/test_inverse_kinematics.py -v
```

---

# Research Importance

Damped Least Squares provides the numerical foundation for the advanced controllers implemented later in the project.

The development sequence is:

```text
Forward Kinematics
        ↓
Jacobian
        ↓
Basic Inverse Kinematics
        ↓
Damped Least Squares
        ↓
Adaptive Damping
        ↓
Singularity Avoidance
        ↓
Joint-Limit Avoidance
        ↓
Multi-Objective IK
```

---

# Current Role in the Project

DLS is used as the core primary-task solver because it provides:

- Numerical robustness
- Stable inverse kinematics
- Better behavior near singularity
- Compatibility with redundant position control
- A foundation for secondary objectives

---

# Main Source Files

```text
src/inverse_kinematics.py
src/jacobian.py
src/kinematics.py
examples/inverse_kinematics_demo.py
tests/test_inverse_kinematics.py
```

---

# Related Wiki Pages

- [Jacobian Derivation](Jacobian-Derivation)
- [Singularity Analysis](Singularity-Analysis)
- [Adaptive Damping](Adaptive-Damping)
- [Singularity Avoidance](Singularity-Avoidance)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)