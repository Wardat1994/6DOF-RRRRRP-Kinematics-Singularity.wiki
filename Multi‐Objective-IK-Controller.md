# Multi-Objective IK Controller

## Overview

The Multi-Objective Inverse Kinematics controller combines the main control and safety components developed in this project into a single redundancy-resolution framework.

The controller simultaneously considers:

```text
Primary Task:
Cartesian Position Tracking

Secondary Objectives:
Singularity Avoidance
+
Joint-Limit Avoidance

Constraint Layer:
Protected Joint Safety Bounds
```

The primary Cartesian task is solved using Adaptive Damped Least Squares.

The secondary objectives exploit the redundancy of the current Cartesian position-control problem.

---

# Control Objective

The desired Cartesian position is:

```math
p_d
=
\begin{bmatrix}
x_d \\
y_d \\
z_d
\end{bmatrix}
```

The current end-effector position is:

```math
p_e
=
\begin{bmatrix}
x \\
y \\
z
\end{bmatrix}
```

The Cartesian position error is:

```math
e
=
p_d-p_e
```

The primary objective is:

```math
\|e\|
\rightarrow
0
```

---

# Generalized Joint Vector

The complete generalized configuration is:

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

The robot therefore has six generalized coordinates for a three-dimensional Cartesian position task.

The translational Jacobian is:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

This provides redundancy that can be used for secondary objectives.

---

# Controller Architecture

The complete controller can be represented as:

```text
Current Joint Configuration
        ↓
Forward Kinematics
        ↓
Cartesian Position Error
        ↓
Translational Jacobian
        ↓
Singular Value Decomposition
        ↓
Adaptive Damping
        ↓
Primary DLS Correction
        ↓
Secondary Objectives
        ├── Singularity Avoidance
        └── Joint-Limit Avoidance
        ↓
Damped Task-Priority Projection
        ↓
Total Generalized Correction
        ↓
Step Limiting
        ↓
Protected Joint Safety Bounds
        ↓
Physical Joint Limits
        ↓
Updated Configuration
```

---

# Primary Task: Adaptive DLS

The primary Cartesian correction is computed using:

```math
\Delta q_p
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

The damping coefficient therefore adapts according to the minimum singular value of the translational Jacobian.

---

# Minimum Singular Value

The controller evaluates:

```math
\sigma_{\min}(J_v)
```

using Singular Value Decomposition:

```math
J_v
=
U\Sigma V^T
```

The minimum singular value is:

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

# Adaptive Damping

The controller uses:

```math
\sigma_{\text{threshold}}
=
0.10
```

as the current default singularity threshold.

For:

```math
\sigma_{\min}
\geq
\sigma_{\text{threshold}}
```

the damping approaches:

```math
\lambda_{\min}
```

For:

```math
\sigma_{\min}
<
\sigma_{\text{threshold}}
```

the damping increases toward:

```math
\lambda_{\max}
```

The current default parameters are:

```text
lambda_min = 1e-4
lambda_max = 0.20
```

---

# Secondary Objective 1: Singularity Avoidance

The singularity-avoidance objective attempts to increase:

```math
\sigma_{\min}(J_v)
```

The numerical gradient is:

```math
g_s
=
\nabla_{q_g}
\sigma_{\min}
```

The gradient is estimated using central finite differences.

---

# Singularity Activation

Unlike the original standalone Singularity Avoidance implementation, the Multi-Objective controller activates this secondary objective only when the robot is sufficiently close to a singular region.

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

Therefore:

```text
sigma_min >= threshold
→ singularity activation = 0
```

and:

```text
sigma_min → 0
→ singularity activation → 1
```

---

# Singularity Command

The normalized singularity direction is conceptually:

```math
\hat{g}_s
=
\frac{
g_s
}{
\|g_s\|
}
```

The singularity-related secondary command is:

```math
u_s
=
k_s
a_s
\hat{g}_s
```

where:

```math
k_s
```

is the singularity-avoidance gain.

The current default gain is approximately:

```text
0.005
```

---

# Secondary Objective 2: Joint-Limit Avoidance

The controller also evaluates the proximity of all generalized coordinates to their limits.

The normalized coordinate is:

```math
\bar{q}_i
=
\frac{
q_i-q_{c,i}
}{
r_i
}
```

where:

```math
q_c
=
\frac{
q_{\max}+q_{\min}
}{2}
```

and:

```math
r
=
\frac{
q_{\max}-q_{\min}
}{2}
```

---

# Joint-Limit Risk

The maximum normalized utilization is:

```math
r_q
=
\max_i
|\bar{q}_i|
```

The current Joint-Limit Avoidance activation threshold is:

```text
0.80
```

---

# Joint-Limit Activation

The activation level is:

```math
a_l
=
\operatorname{clip}
\left(
\frac{
r_q-a
}{
1-a
},
0,
1
\right)
```

where:

```math
a=0.80
```

Therefore:

```text
r_q <= 0.80
→ activation = 0
```

```text
r_q approaches 1
→ activation approaches 1
```

---

# Joint-Limit Avoidance Direction

The Joint-Limit Avoidance direction attempts to move the robot away from active boundaries.

Conceptually:

```math
g_l
=
-\nabla C(q_g)
```

where:

```math
C(q_g)
```

is the Joint-Limit Avoidance cost.

The direction is calculated in normalized generalized coordinates.

---

# Adaptive Joint-Limit Gain

The controller increases the effective Joint-Limit Avoidance gain as the risk increases.

The implemented structure is:

```math
k_{l,\text{eff}}
=
k_l
a_l
\left[
1+
(M-1)a_l
\right]
```

where:

- `k_l` is the base Joint-Limit Avoidance gain
- `a_l` is the current activation level
- `M` is the maximum gain multiplier

The current default values are approximately:

```text
joint_limit_gain = 0.005
joint_limit_max_multiplier = 5.0
```

---

# Joint-Limit Command

The Joint-Limit Avoidance command is therefore:

```math
u_l
=
k_{l,\text{eff}}
\hat{g}_l
```

where:

```math
\hat{g}_l
```

is the normalized avoidance direction.

---

# Combined Secondary Command

The complete secondary command before projection is:

```math
u_{\text{secondary}}
=
u_s
+
u_l
```

or:

```math
u_{\text{secondary}}
=
k_sa_s\hat{g}_s
+
k_{l,\text{eff}}\hat{g}_l
```

This combines:

```text
Singularity Avoidance
+
Joint-Limit Avoidance
```

within one generalized joint-space command.

---

# Damped Task-Priority Projection

The secondary command is projected using:

```math
N_\lambda
=
I
-
J_\lambda^\#
J_v
```

The projected secondary correction is:

```math
\Delta q_s
=
N_\lambda
u_{\text{secondary}}
```

---

# Important Projector Interpretation

Because:

```math
J_\lambda^\#
```

is a damped pseudoinverse, the projector:

```math
N_\lambda
=
I
-
J_\lambda^\#
J_v
```

is not an exact Moore–Penrose null-space projector when:

```math
\lambda>0
```

It is better interpreted as a:

```text
Damped Task-Priority Projector
```

Therefore, secondary objectives can produce a small interaction with the primary Cartesian task.

This interaction is monitored through the Cartesian error.

---

# Total Generalized Correction

The complete controller update is:

```math
\Delta q
=
\Delta q_p
+
\Delta q_s
```

Therefore:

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

This is the central equation of the current Multi-Objective IK controller.

---

# Step Limiting

The total generalized correction is limited to avoid excessively large updates.

For the revolute joints, the maximum increment is constrained per iteration.

The prismatic joint increment is also constrained separately.

This reduces:

- Numerical jumps
- Oscillation
- Instability
- Excessively large configuration changes

---

# Protected Joint Safety Bounds

After the proposed generalized update is calculated, the configuration is constrained to the protected safety region.

The current safety margin is:

```text
5%
```

The protected bounds are:

```math
q_{\text{safe,min}}
=
q_c
-
0.95r
```

and:

```math
q_{\text{safe,max}}
=
q_c
+
0.95r
```

for the default:

```text
safety_margin = 0.05
```

---

# Protected Configuration Update

Conceptually:

```python
q_proposed = q_current + delta_q

q_safe = np.clip(
    q_proposed,
    safe_min,
    safe_max
)
```

The absolute physical limits are retained as an additional outer constraint.

---

# Why Protected Bounds Are Important

The Joint-Limit Avoidance term is a soft optimization objective.

It does not alone guarantee a minimum safety distance from the physical limits.

The protected bounds provide an explicit constraint layer.

Therefore, the current joint-safety architecture is:

```text
Joint-Limit Avoidance
+
Adaptive Avoidance Strength
+
Protected Joint Safety Bounds
+
Physical Limits
```

---

# Multi-Objective IK Step

The main control step is implemented in:

```python
multi_objective_ik_step()
```

The function performs:

```text
1. Forward kinematics

2. Cartesian error calculation

3. Translational Jacobian calculation

4. Adaptive damping calculation

5. Primary DLS correction

6. Singularity activation calculation

7. sigma_min gradient calculation

8. Joint-limit activation calculation

9. Joint-limit avoidance direction calculation

10. Combined secondary command calculation

11. Damped task-priority projection

12. Total generalized correction

13. Step limiting

14. Protected joint-limit enforcement

15. Updated robot configuration
```

---

# Complete Solver

The iterative solver is:

```python
solve_multi_objective_ik()
```

It repeatedly calls:

```python
multi_objective_ik_step()
```

until either:

```text
Cartesian error <= tolerance
```

or:

```text
Maximum iterations reached
```

---

# Recorded Metrics

The solver records several histories for later analysis.

These include:

```text
Cartesian position
Cartesian error
sigma_min
Singularity activation
Adaptive damping
Joint-limit margin
Joint-limit cost
Joint-limit activation
Singularity activity
Joint-limit activity
Projected secondary activity
Revolute-joint configuration
Prismatic-joint displacement
```

These histories allow the complete controller behavior to be analyzed rather than evaluating only the final solution.

---

# Experimental Initial Configuration

The comparison experiment used a difficult starting configuration close to both a translational singularity and joint limits.

The initial revolute configuration was approximately:

```text
[-40.185°, 60.300°, 53.672°, 33.222°, 78.732°]
```

with:

```text
d6 = 0.4647 m
```

The initial minimum singular value was:

```text
1.93697243e-05
```

The initial joint-limit margin was:

```text
0.06800000
```

The initial joint-limit cost was:

```text
0.28773800
```

---

# Target Configuration

The Cartesian target was generated from the reference configuration:

```text
[-70°, 10°, 30°, -20°, 15°]
```

with:

```text
d6 = 0.22 m
```

The inverse-kinematics algorithms were then asked to reach the Cartesian target from the difficult initial configuration.

---

# Compared Methods

Four methods were compared:

```text
1. Adaptive DLS

2. Adaptive DLS + Singularity Avoidance

3. Adaptive DLS + Joint-Limit Avoidance

4. Multi-Objective IK
```

The comparison evaluates:

```text
Convergence
Cartesian error
Minimum singular value
Joint-limit margin
Joint-limit cost
Iteration count
Secondary-task activity
Cartesian path
```

---

# Adaptive DLS Result

```text
Converged:
True

Iterations:
155

Final Cartesian error:
9.66617368e-05 m

Final sigma_min:
9.79932361e-01

Final joint-limit margin:
approximately 0

Final joint-limit cost:
1.00000000
```

This solution reached the Cartesian target but moved at least one generalized coordinate to a physical boundary.

---

# Singularity Avoidance Result

```text
Converged:
True

Iterations:
33

Final Cartesian error:
9.63488618e-05 m

Final sigma_min:
9.94639769e-01

Final joint-limit margin:
0.03103274

Final joint-limit cost:
0.35687417
```

The singularity metric improved, but the final configuration remained relatively close to a joint boundary.

---

# Joint-Limit Avoidance Result

```text
Converged:
True

Iterations:
34

Final Cartesian error:
5.53069285e-05 m

Final sigma_min:
9.93653858e-01

Final joint-limit margin:
0.03719164

Final joint-limit cost:
0.33462252
```

The Joint-Limit Avoidance objective improved the configuration but did not maintain the later protected 5% margin by itself.

---

# Multi-Objective IK Result

```text
Converged:
True

Iterations:
33

Final Cartesian error:
7.18180001e-05 m

Final sigma_min:
1.01351868e+00

Final joint-limit margin:
0.13176671

Final joint-limit cost:
0.05972685
```

For this experiment, the controller successfully combined Cartesian convergence with improved singularity and joint-limit metrics.

---

# Secondary-Task Activity

The measured secondary-task activity was:

```text
Maximum singularity activity:
4.99903151e-03

Maximum joint-limit activity:
1.50000000e-02

Maximum projected secondary activity:
1.47972816e-02
```

This confirms that both secondary objectives were active during the tested motion.

---

# Error Comparison

The Cartesian error comparison is stored in:

```text
results/multi_objective_error_comparison.png
```

![Multi-Objective Error Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/multi_objective_error_comparison.png)

---

# Minimum Singular Value Comparison

The singularity comparison is stored in:

```text
results/multi_objective_sigma_min_comparison.png
```

![Multi-Objective Sigma Minimum](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/multi_objective_sigma_min_comparison.png)

---

# Joint-Limit Margin Comparison

The joint-limit safety comparison is stored in:

```text
results/multi_objective_joint_limit_margin.png
```

![Multi-Objective Joint-Limit Margin](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/multi_objective_joint_limit_margin.png)

An important observation is that the Multi-Objective solution respects the protected safety boundary.

This behavior is supported by the explicit protected bounds and should not be attributed to the projected Joint-Limit Avoidance term alone.

---

# Cartesian Path Comparison

The Cartesian path comparison is stored in:

```text
results/multi_objective_path_comparison.png
```

![Multi-Objective Path Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/multi_objective_path_comparison.png)

---

# Iteration Comparison

For the tested experiment:

| Method | Iterations |
|---|---:|
| Adaptive DLS | 155 |
| Singularity Avoidance | 33 |
| Joint-Limit Avoidance | 34 |
| Multi-Objective IK | 33 |

All four methods converged for this specific scenario.

The iteration counts should be interpreted as results of this experiment rather than universal performance guarantees.

---

# Cartesian Accuracy

The final Cartesian errors were:

| Method | Final Error |
|---|---:|
| Adaptive DLS | 9.66617368e-05 m |
| Singularity Avoidance | 9.63488618e-05 m |
| Joint-Limit Avoidance | 5.53069285e-05 m |
| Multi-Objective IK | 7.18180001e-05 m |

All values were below:

```math
10^{-4}\text{ m}
```

for this experiment.

---

# Singularity Metric Comparison

The final values of:

```math
\sigma_{\min}(J_v)
```

were:

| Method | Final sigma_min |
|---|---:|
| Adaptive DLS | 0.979932361 |
| Singularity Avoidance | 0.994639769 |
| Joint-Limit Avoidance | 0.993653858 |
| Multi-Objective IK | 1.01351868 |

These values describe the final configurations obtained in this specific experiment.

---

# Joint-Limit Safety Comparison

The final normalized margins were:

| Method | Final Margin |
|---|---:|
| Adaptive DLS | ≈ 0 |
| Singularity Avoidance | 0.03103274 |
| Joint-Limit Avoidance | 0.03719164 |
| Multi-Objective IK | 0.13176671 |

The Multi-Objective controller also uses the explicit protected safety margin during the iterative solution.

---

# Important Research Interpretation

The numerical experiment demonstrates that the proposed framework can simultaneously handle:

```text
Cartesian position tracking
+
Adaptive singularity regularization
+
Singularity avoidance
+
Joint-limit avoidance
+
Protected joint safety
```

for the tested scenario.

However, these results should not be interpreted as proof of global optimality or universal superiority.

Further evaluation across larger configuration and target sets is required for stronger statistical conclusions.

---

# Current Limitations

The current controller is primarily a kinematic research implementation.

Important limitations include:

- Position-only Cartesian task
- Finite-difference singularity gradient
- Damped rather than exact null-space projection
- Mixed revolute/prismatic physical units
- Gain parameters selected numerically
- No obstacle avoidance yet
- No dynamic model
- No torque constraints
- No acceleration optimization
- No hardware feedback
- No global optimality guarantee

---

# Mixed-Unit Joint Space

The generalized joint vector contains:

```text
Radians
+
Meters
```

This means that generalized vector norms and gradient normalization depend on variables with different physical units.

The Joint-Limit Avoidance module partly addresses this through normalized coordinates.

Future work may extend this concept to the complete redundancy-resolution metric.

Possible approaches include:

- Weighted pseudoinverse
- Normalized generalized coordinates
- Joint-space metric matrix
- Dimensionless optimization variables

---

# Future Obstacle Avoidance

Obstacle avoidance is the next planned secondary objective.

The future controller may become:

```math
u_{\text{secondary}}
=
u_s
+
u_l
+
u_o
```

where:

```math
u_o
```

represents an obstacle-avoidance command.

The controller architecture would then become:

```text
Primary:
Cartesian Position Tracking

Secondary:
Singularity Avoidance
Joint-Limit Avoidance
Obstacle Avoidance

Constraints:
Protected Joint Safety
Physical Joint Limits
```

---

# Future Hierarchical Control

A more advanced implementation could replace the current combined secondary command with strict task hierarchy.

For example:

```text
Priority 1:
Cartesian Tracking

Priority 2:
Collision Avoidance

Priority 3:
Joint-Limit Avoidance

Priority 4:
Singularity Optimization
```

This could be implemented using:

- Hierarchical quadratic programming
- Task-priority inverse kinematics
- Weighted least squares
- Constrained optimization

---

# Python Implementation

The controller is implemented in:

```text
src/multi_objective_ik.py
```

Main functions include:

```text
normalize_vector()
singularity_activation()
joint_limit_activation_level()
protected_joint_limits()
multi_objective_ik_step()
solve_multi_objective_ik()
```

---

# Running the Demo

Run:

```bash
python examples/multi_objective_ik_demo.py
```

The script compares all four controller variants and generates:

```text
results/multi_objective_error_comparison.png
results/multi_objective_sigma_min_comparison.png
results/multi_objective_joint_limit_margin.png
results/multi_objective_path_comparison.png
```

---

# Testing

The Multi-Objective controller is tested in:

```text
tests/test_multi_objective_ik.py
```

Run:

```bash
python -m pytest tests/test_multi_objective_ik.py -v
```

For the complete project:

```bash
python -m pytest tests -v
```

---

# Development Sequence

The Multi-Objective controller represents the integration point of the current project:

```text
Forward Kinematics
        ↓
Jacobian Modeling
        ↓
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
        ↓
Future Obstacle Avoidance
```

---

# Main Source Files

```text
src/multi_objective_ik.py
src/adaptive_damping.py
src/singularity_avoidance.py
src/joint_limit_avoidance.py
src/jacobian.py
src/kinematics.py

examples/multi_objective_ik_demo.py

tests/test_multi_objective_ik.py
```

---

# Related Wiki Pages

- [Damped Least Squares](Damped-Least-Squares)
- [Adaptive Damping](Adaptive-Damping)
- [Singularity Avoidance](Singularity-Avoidance)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Protected Joint Safety Margin](Protected-Joint-Safety-Margin)
- [Experimental Results](Experimental-Results)
- [Obstacle Avoidance](Obstacle-Avoidance)