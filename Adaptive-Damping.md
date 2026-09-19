# Adaptive Damping

## Overview

Adaptive Damping improves the robustness and efficiency of the Damped Least Squares inverse-kinematics method by automatically changing the damping coefficient according to the current singularity condition of the translational Jacobian.

The current controller monitors:

```math
\sigma_{\min}(J_v)
```

where:

```math
J_v \in \mathbb{R}^{3\times6}
```

is the translational Jacobian.

The central idea is:

```text
Far from singularity
        ↓
Small damping

Near singularity
        ↓
Large damping
```

This provides a better compromise between convergence speed and numerical stability than using one fixed damping coefficient everywhere.

---

# Motivation

A fixed Damping Least Squares controller uses:

```math
\lambda
=
\text{constant}
```

for all robot configurations.

This creates a compromise.

If the selected damping value is too small:

```text
Near singularity
→ insufficient numerical regularization
```

If the selected damping value is too large:

```text
Well-conditioned region
→ unnecessarily slow convergence
```

Adaptive damping addresses this problem by selecting:

```math
\lambda
=
f(\sigma_{\min})
```

at every inverse-kinematics iteration.

---

# Minimum Singular Value

The current adaptive damping method uses the minimum singular value of the translational Jacobian:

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

where:

```math
J_v
=
U\Sigma V^T
```

As:

```math
\sigma_{\min}
\rightarrow
0
```

the manipulator approaches a translational singularity.

Therefore, the minimum singular value is used as the principal conditioning indicator for damping adaptation.

---

# Adaptive Damping Principle

The controller defines a singular-value threshold:

```math
\sigma_{\text{threshold}}
```

If:

```math
\sigma_{\min}
\geq
\sigma_{\text{threshold}}
```

the configuration is treated as sufficiently far from singularity.

The damping coefficient is then set close to:

```math
\lambda_{\min}
```

If:

```math
\sigma_{\min}
<
\sigma_{\text{threshold}}
```

the damping coefficient increases toward:

```math
\lambda_{\max}
```

---

# Implemented Damping Law

The current implementation uses:

```math
\lambda
=
\lambda_{\min}
+
\left(
\lambda_{\max}
-
\lambda_{\min}
\right)
\left[
1
-
\left(
\frac{
\sigma_{\min}
}{
\sigma_{\text{threshold}}
}
\right)^2
\right]
```

when:

```math
\sigma_{\min}
<
\sigma_{\text{threshold}}
```

and:

```math
\lambda
=
\lambda_{\min}
```

when:

```math
\sigma_{\min}
\geq
\sigma_{\text{threshold}}
```

This provides a smooth increase in damping as the robot approaches a singular region.

---

# Damping Behavior

The behavior can be summarized as:

```text
sigma_min >= threshold
        ↓
lambda = lambda_min
```

and:

```text
sigma_min decreases
        ↓
lambda increases
```

until:

```text
sigma_min → 0
        ↓
lambda → lambda_max
```

---

# Current Default Parameters

The current experiments commonly use:

```text
sigma_threshold = 0.10
lambda_min      = 1e-4
lambda_max      = 0.20
```

These values are numerical controller parameters and can be modified for further experiments.

---

# Adaptive DLS Pseudoinverse

After calculating the adaptive damping coefficient, the Damped Least Squares pseudoinverse is:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T
+
\lambda^2I
\right)^{-1}
```

The important difference is that:

```math
\lambda
```

is no longer constant.

Instead:

```math
\lambda
=
f(\sigma_{\min})
```

---

# Cartesian Correction

The generalized joint correction remains:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
```

where:

```math
e
=
p_d-p_e
```

is the Cartesian position error.

Therefore, Adaptive DLS changes the numerical regularization while preserving the same primary Cartesian position-control structure.

---

# Iterative Adaptive IK

The iterative process becomes:

```text
Current Joint Configuration
        ↓
Forward Kinematics
        ↓
Cartesian Error
        ↓
Translational Jacobian
        ↓
Singular Value Decomposition
        ↓
sigma_min
        ↓
Adaptive Damping Calculation
        ↓
Adaptive DLS Pseudoinverse
        ↓
Generalized Joint Correction
        ↓
Updated Configuration
        ↓
Repeat
```

---

# Python Implementation

Adaptive damping is implemented in:

```text
src/adaptive_damping.py
```

The main functions are:

```text
calculate_adaptive_damping()
adaptive_dls_pseudoinverse()
solve_position_ik_adaptive()
```

---

# Adaptive Damping Function

The function:

```python
calculate_adaptive_damping(
    J,
    sigma_threshold=0.10,
    lambda_min=1e-4,
    lambda_max=0.20
)
```

returns:

```text
damping
sigma_min
```

The minimum singular value is calculated using:

```python
singular_values = np.linalg.svd(
    J,
    compute_uv=False
)
```

and:

```python
sigma_min = np.min(
    singular_values
)
```

---

# Adaptive Pseudoinverse Function

The function:

```python
adaptive_dls_pseudoinverse(
    J,
    sigma_threshold=0.10,
    lambda_min=1e-4,
    lambda_max=0.20
)
```

returns:

```text
J_dls
damping
sigma_min
```

This allows the controller to monitor both the Jacobian conditioning and the damping value at every iteration.

---

# Adaptive IK Solver

The complete solver is:

```python
solve_position_ik_adaptive()
```

It stores:

- Cartesian position history
- Cartesian error history
- Damping history
- Minimum singular value history
- Revolute-joint history
- Prismatic-joint history
- Final position
- Final Cartesian error
- Convergence state
- Number of iterations

---

# Fixed DLS vs Adaptive DLS

The repository includes a direct comparison between:

```text
Fixed DLS
```

and:

```text
Adaptive DLS
```

The purpose of the experiment is to evaluate:

- Cartesian error convergence
- Damping evolution
- Minimum singular value evolution
- Cartesian path behavior

---

# Error Comparison

The error convergence comparison is stored in:

```text
results/dls_error_comparison.png
```

![DLS Error Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/dls_error_comparison.png)

This figure shows how the Cartesian error evolves for the two damping strategies.

---

# Damping Comparison

The damping-history comparison is stored in:

```text
results/dls_damping_comparison.png
```

![DLS Damping Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/dls_damping_comparison.png)

The adaptive controller changes the damping according to the current Jacobian conditioning.

---

# Minimum Singular Value Comparison

The singularity metric comparison is stored in:

```text
results/dls_sigma_min_comparison.png
```

![DLS Sigma Minimum Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/dls_sigma_min_comparison.png)

This figure shows the relationship between controller behavior and the evolving minimum singular value.

---

# Cartesian Path Comparison

The Cartesian path comparison is stored in:

```text
results/dls_path_comparison.png
```

![DLS Path Comparison](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/dls_path_comparison.png)

This allows the effect of damping selection on the end-effector motion to be inspected geometrically.

---

# Running the Demo

Run:

```bash
python examples/adaptive_damping_demo.py
```

The script generates the comparison figures and prints the numerical controller results.

---

# Relationship to Singularity

Adaptive damping reacts to singularity proximity but does not actively optimize the robot configuration.

This distinction is important.

Adaptive damping performs:

```text
Numerical stabilization
```

while Singularity Avoidance performs:

```text
Configuration optimization
```

Therefore:

```text
Adaptive Damping
≠
Singularity Avoidance
```

The two methods serve complementary purposes.

---

# Example Interpretation

Suppose:

```math
\sigma_{\min}
\approx
0
```

Then:

```math
\lambda
\approx
\lambda_{\max}
```

The controller becomes strongly regularized.

As the robot moves away from the singular region:

```math
\sigma_{\min}
\uparrow
```

and:

```math
\lambda
\downarrow
```

until:

```math
\lambda
\approx
\lambda_{\min}
```

This improves convergence efficiency in well-conditioned regions.

---

# Adaptive Damping and Singularity Avoidance

The singularity-avoidance controller uses Adaptive DLS as its primary Cartesian task solver.

Conceptually:

```math
\Delta q
=
\Delta q_{\text{primary}}
+
\Delta q_{\text{secondary}}
```

where:

```math
\Delta q_{\text{primary}}
=
\alpha
J_\lambda^\#
e
```

and:

```math
\lambda
=
f(\sigma_{\min})
```

The secondary task then attempts to increase the minimum singular value.

---

# Adaptive Damping and Joint-Limit Avoidance

The Joint-Limit Avoidance controller also uses Adaptive DLS for the primary Cartesian position task.

The controller structure is:

```text
Adaptive DLS
        ↓
Primary Cartesian Tracking
        +
Joint-Limit Secondary Objective
```

This means the primary inverse-kinematics calculation remains numerically stabilized near singularities.

---

# Adaptive Damping and Multi-Objective IK

The current Multi-Objective IK controller uses Adaptive DLS as the central primary-task solver.

The full controller combines:

```text
Adaptive DLS
+
Activated Singularity Avoidance
+
Adaptive Joint-Limit Avoidance
+
Protected Joint Safety Bounds
```

Therefore, adaptive damping remains active even when multiple secondary objectives are present.

---

# Advantages

Adaptive damping provides several advantages:

- Improved numerical stability near singularities
- Reduced unnecessary damping far from singularities
- Better convergence behavior
- Automatic response to Jacobian conditioning
- Compatibility with redundant inverse kinematics
- Compatibility with secondary objectives
- Simple numerical implementation

---

# Limitations

Adaptive damping does not by itself guarantee:

- Singularity avoidance
- Joint-limit avoidance
- Collision avoidance
- Optimal joint configuration
- Globally optimal motion

It only modifies the numerical regularization of the inverse-kinematics solution.

These additional objectives require separate control terms.

---

# Testing

Adaptive damping is tested in:

```text
tests/test_adaptive_damping.py
```

The tests include:

- Damping behavior far from singularity
- Damping behavior near singularity
- Adaptive pseudoinverse dimensions
- Numerical validity
- IK convergence
- Final Cartesian position accuracy
- Error reduction
- History recording

Run:

```bash
python -m pytest tests/test_adaptive_damping.py -v
```

---

# Research Development Sequence

Adaptive damping represents the next stage after basic DLS:

```text
Basic Inverse Kinematics
        ↓
Fixed DLS
        ↓
Adaptive DLS
        ↓
Singularity Avoidance
        ↓
Joint-Limit Avoidance
        ↓
Multi-Objective IK
```

---

# Main Source Files

```text
src/adaptive_damping.py
src/inverse_kinematics.py
src/jacobian.py
src/singularity_avoidance.py
src/joint_limit_avoidance.py
src/multi_objective_ik.py
examples/adaptive_damping_demo.py
tests/test_adaptive_damping.py
```

---

# Related Wiki Pages

- [Damped Least Squares](Damped-Least-Squares)
- [Singularity Analysis](Singularity-Analysis)
- [Singularity Avoidance](Singularity-Avoidance)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)