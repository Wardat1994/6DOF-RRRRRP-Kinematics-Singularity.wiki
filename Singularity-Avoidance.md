# Singularity Avoidance

## Overview

Singularity Avoidance extends the inverse-kinematics controller with a secondary objective that actively moves the robot away from translational singular configurations while maintaining Cartesian position tracking.

The current controller is based on the translational Jacobian:

```math
J_v \in \mathbb{R}^{3\times6}
```

and monitors the minimum singular value:

```math
\sigma_{\min}(J_v)
```

The main objective is to increase:

```math
\sigma_{\min}
```

when the manipulator approaches a poorly conditioned configuration.

---

# Why Singularity Avoidance Is Needed

Adaptive Damping improves numerical stability near singular configurations, but it does not actively change the robot configuration to increase the distance from singularity.

Therefore:

```text
Adaptive Damping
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

# Translational Singularity Metric

The controller uses Singular Value Decomposition:

```math
J_v
=
U\Sigma V^T
```

The three translational singular values are:

```math
\sigma_1,
\quad
\sigma_2,
\quad
\sigma_3
```

and:

```math
\sigma_{\min}
=
\min
\left(
\sigma_1,
\sigma_2,
\sigma_3
\right)
```

As:

```math
\sigma_{\min}
\rightarrow
0
```

the manipulator approaches a translational singularity.

---

# Singularity-Avoidance Objective

The secondary objective attempts to maximize:

```math
\sigma_{\min}(J_v)
```

with respect to the generalized robot configuration.

The corresponding gradient is:

```math
\nabla_q
\sigma_{\min}
```

where the generalized coordinates are:

```math
q =
\begin{bmatrix}
\theta_1 \\
\theta_2 \\
\theta_3 \\
\theta_4 \\
\theta_5 \\
d_6
\end{bmatrix}
```

The gradient is:

```math
\nabla_q\sigma_{\min}
=
\begin{bmatrix}
\frac{\partial\sigma_{\min}}{\partial\theta_1}
\\
\frac{\partial\sigma_{\min}}{\partial\theta_2}
\\
\frac{\partial\sigma_{\min}}{\partial\theta_3}
\\
\frac{\partial\sigma_{\min}}{\partial\theta_4}
\\
\frac{\partial\sigma_{\min}}{\partial\theta_5}
\\
\frac{\partial\sigma_{\min}}{\partial d_6}
\end{bmatrix}
```

---

# Numerical Gradient Estimation

The project estimates the singularity gradient numerically using central finite differences.

For a revolute joint:

```math
\frac{
\partial\sigma_{\min}
}{
\partial q_i
}
\approx
\frac{
\sigma_{\min}(q_i+\varepsilon)
-
\sigma_{\min}(q_i-\varepsilon)
}{
2\varepsilon
}
```

For the prismatic coordinate:

```math
\frac{
\partial\sigma_{\min}
}{
\partial d_6
}
\approx
\frac{
\sigma_{\min}(d_6+\varepsilon)
-
\sigma_{\min}(d_6-\varepsilon)
}{
2\varepsilon
}
```

---

# Gradient Direction

The raw gradient is normalized before it is used as a secondary-task direction.

Conceptually:

```math
g_s
=
\frac{
\nabla_q\sigma_{\min}
}{
\left\|
\nabla_q\sigma_{\min}
\right\|
}
```

If the gradient norm is numerically negligible, a zero secondary direction is used.

---

# Primary Cartesian Task

The primary task remains Cartesian position tracking.

The Cartesian error is:

```math
e
=
p_d-p_e
```

The primary correction is computed using Adaptive Damped Least Squares:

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

and:

```math
\lambda
=
f(\sigma_{\min})
```

---

# Damped Task-Priority Projector

The current implementation uses the damped projector:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

The singularity-avoidance motion is projected as:

```math
\Delta q_s
=
k_s
N_\lambda
g_s
```

where:

```math
k_s
```

is the singularity-avoidance gain.

---

# Complete Joint Update

The total generalized correction is:

```math
\Delta q
=
\Delta q_{\text{primary}}
+
\Delta q_s
```

or:

```math
\Delta q
=
\alpha J_\lambda^\#e
+
k_s
\left(
I-J_\lambda^\#J_v
\right)
g_s
```

This allows the controller to continue tracking the Cartesian target while simultaneously changing the redundant joint configuration.

---

# Interpretation

The controller has two objectives:

```text
Primary Objective
↓
Reach the desired Cartesian position
```

and:

```text
Secondary Objective
↓
Increase sigma_min
```

The secondary task attempts to exploit kinematic redundancy without replacing the primary Cartesian task.

---

# Important Projector Note

Because:

```math
J_\lambda^\#
```

is a damped pseudoinverse, the matrix:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

is not an exact Moore–Penrose null-space projector when:

```math
\lambda>0
```

Therefore, the secondary task may have a small interaction with the primary Cartesian task.

This interaction is evaluated through the Cartesian tracking error.

---

# Increment Limits

The controller limits the maximum generalized-joint correction per iteration.

For revolute joints:

```text
Maximum step ≈ 5 degrees per iteration
```

For the prismatic joint:

```text
Maximum step ≈ 0.02 m per iteration
```

These limits help prevent excessively large numerical updates.

---

# Hard Joint Limits

After every iteration, the physical joint limits are still enforced.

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

For Joint 6:

```math
0.03
\leq
d_6
\leq
0.48
```

Dedicated Joint-Limit Avoidance is implemented separately.

---

# Python Implementation

Singularity avoidance is implemented in:

```text
src/singularity_avoidance.py
```

Important functions include:

```text
translational_sigma_min()
sigma_min_gradient()
singularity_avoidance_step()
solve_position_ik_with_singularity_avoidance()
```

---

# Minimum Singular Value Function

The function:

```python
translational_sigma_min(
    q,
    d6
)
```

calculates the translational Jacobian and returns its smallest singular value.

Conceptually:

```python
J = translational_jacobian(
    q,
    d6
)

singular_values = np.linalg.svd(
    J,
    compute_uv=False
)

sigma_min = np.min(
    singular_values
)
```

---

# Gradient Function

The function:

```python
sigma_min_gradient(
    q,
    d6
)
```

estimates the generalized gradient numerically.

It returns a six-element vector corresponding to:

```text
theta1
theta2
theta3
theta4
theta5
d6
```

---

# Single Avoidance Step

The function:

```python
singularity_avoidance_step()
```

calculates:

- Current Cartesian position
- Cartesian error
- Translational Jacobian
- Adaptive damping
- Minimum singular value
- Primary DLS correction
- Singular-value gradient
- Damped projected secondary correction
- Total generalized correction

---

# Complete Solver

The function:

```python
solve_position_ik_with_singularity_avoidance()
```

iterates until:

```text
Cartesian error <= tolerance
```

or:

```text
Maximum iterations reached
```

The solver records:

- Cartesian position history
- Cartesian error history
- Minimum singular value history
- Damping history
- Avoidance activity history
- Revolute-joint history
- Prismatic-joint history

---

# Comparison Experiment

The repository contains a direct comparison between:

```text
Adaptive DLS
```

and:

```text
Adaptive DLS
+
Singularity Avoidance
```

The initial configuration was intentionally chosen very close to a translational singularity.

The initial value was:

```text
Initial sigma_min:
1.93697243e-05
```

---

# Adaptive DLS Result

For the evaluated scenario:

```text
Converged:
True

Iterations:
155

Final Cartesian error:
9.66617368e-05 m

Final sigma_min:
9.79932361e-01
```

---

# Singularity-Avoidance Result

With the singularity-avoidance secondary objective:

```text
Converged:
True

Iterations:
33

Final Cartesian error:
9.63488618e-05 m

Final sigma_min:
9.94639769e-01

Maximum avoidance activity:
4.98587332e-03
```

The avoidance term was therefore numerically active during the experiment.

---

# Interpretation of the Experiment

For this specific numerical scenario:

```text
Adaptive DLS:
155 iterations
```

compared with:

```text
Adaptive DLS + Singularity Avoidance:
33 iterations
```

Both methods converged to a Cartesian error below:

```math
10^{-4}\text{ m}
```

The singularity-avoidance solution also reached a slightly larger final minimum singular value.

These results describe the tested scenario and should not be interpreted as a universal guarantee for every robot configuration.

---

# Minimum Singular Value Comparison

The main singularity comparison figure is:

![Singularity Avoidance Sigma Minimum](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/singularity_avoidance_sigma_min.png)

This plot shows the evolution of:

```math
\sigma_{\min}
```

during the iterative solution.

---

# Cartesian Error Comparison

![Singularity Avoidance Error](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/singularity_avoidance_error.png)

This plot compares the Cartesian error convergence.

---

# Avoidance Activity

![Singularity Avoidance Activity](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/singularity_avoidance_activity.png)

The avoidance activity represents the magnitude of the projected secondary correction.

---

# Cartesian Path

![Singularity Avoidance Path](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/singularity_avoidance_path.png)

The Cartesian paths demonstrate how redundancy resolution can change the robot's internal joint motion while still reaching the same Cartesian target.

---

# Running the Demo

Run:

```bash
python examples/singularity_avoidance_demo.py
```

Generated figures:

```text
results/singularity_avoidance_sigma_min.png
results/singularity_avoidance_error.png
results/singularity_avoidance_activity.png
results/singularity_avoidance_path.png
```

---

# Activated Singularity Avoidance

The later Multi-Objective IK controller improves the original method by activating singularity avoidance only near a singular region.

The activation is:

```math
a_s
=
\operatorname{clip}
\left(
\frac{
\sigma_{\text{threshold}}
-
\sigma_{\min}
}{
\sigma_{\text{threshold}}
},
0,
1
\right)
```

When:

```math
\sigma_{\min}
\geq
\sigma_{\text{threshold}}
```

then:

```math
a_s=0
```

and the singularity-avoidance task becomes inactive.

---

# Why Activation Improves the Controller

Without activation, the controller may continue optimizing:

```math
\sigma_{\min}
```

even when the robot is already far from singularity.

The activation mechanism reduces:

- Unnecessary secondary motion
- Competition with other objectives
- Unnecessary configuration changes

It also makes the controller behavior easier to interpret.

---

# Singularity Avoidance in Multi-Objective IK

The improved Multi-Objective controller uses:

```math
k_s a_s g_s
```

as the singularity-related secondary command.

It is combined with the Joint-Limit Avoidance term:

```math
k_l a_l g_l
```

The complete secondary command is:

```math
q_{\text{secondary}}
=
k_s a_s g_s
+
k_l a_l g_l
```

and then projected using:

```math
N_\lambda
```

---

# Relationship to Joint-Limit Avoidance

Singularity avoidance and Joint-Limit Avoidance can sometimes request different joint motions.

For example:

```text
Singularity objective
→ move one joint toward a specific direction
```

while:

```text
Joint-limit objective
→ move the same joint in the opposite direction
```

The Multi-Objective IK controller must therefore balance both secondary objectives.

---

# Relationship to Obstacle Avoidance

Future Obstacle Avoidance will introduce another secondary objective.

Conceptually:

```math
q_{\text{secondary}}
=
q_{\text{singularity}}
+
q_{\text{joint-limit}}
+
q_{\text{obstacle}}
```

This will extend the current redundancy-resolution architecture.

---

# Current Research Limitation

The singularity gradient currently combines derivatives with respect to:

```text
Revolute coordinates in radians
```

and:

```text
Prismatic displacement in meters
```

Therefore, the generalized gradient operates in a joint space containing mixed physical units.

For more advanced research, a weighted or normalized joint-space metric may be introduced.

Possible future approaches include:

- Normalized generalized coordinates
- Weighted gradients
- Weighted pseudoinverses
- Metric-based redundancy resolution

---

# Testing

Singularity avoidance is tested in:

```text
tests/test_singularity_avoidance.py
```

The tests include:

- Valid minimum singular value
- Gradient dimensions
- Finite gradient values
- Valid avoidance step
- Joint-limit compliance
- Solver convergence
- Final Cartesian accuracy
- History consistency
- Error reduction

Run:

```bash
python -m pytest tests/test_singularity_avoidance.py -v
```

---

# Development Sequence

The singularity-avoidance stage fits into the project as:

```text
Damped Least Squares
        ↓
Adaptive Damping
        ↓
Singularity Avoidance
        ↓
Joint-Limit Avoidance
        ↓
Multi-Objective IK
        ↓
Future Obstacle Avoidance
```

---

# Main Source Files

```text
src/singularity_avoidance.py
src/adaptive_damping.py
src/jacobian.py
src/kinematics.py
src/multi_objective_ik.py
examples/singularity_avoidance_demo.py
tests/test_singularity_avoidance.py
```

---

# Related Wiki Pages

- [Singularity Analysis](Singularity-Analysis)
- [Damped Least Squares](Damped-Least-Squares)
- [Adaptive Damping](Adaptive-Damping)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)