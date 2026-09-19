# Singularity Analysis

## Overview

Singularity analysis is a central part of this project because the Jacobian directly determines how generalized joint motion produces Cartesian end-effector motion.

For the current inverse-kinematics and control framework, the primary task is **three-dimensional Cartesian position control**.

Therefore, the principal matrix used for singularity analysis is the translational Jacobian:

```math
J_v \in \mathbb{R}^{3\times6}
```

The relationship between generalized joint velocity and end-effector Cartesian velocity is:

```math
v_e
=
J_v(q)\dot{q}
```

where:

```math
v_e =
\begin{bmatrix}
\dot{x} \\
\dot{y} \\
\dot{z}
\end{bmatrix}
```

---

# Translational Singularity

For the three-dimensional Cartesian position task, the maximum possible rank of the translational Jacobian is:

```math
\operatorname{rank}(J_v)=3
```

A regular translational configuration satisfies:

```math
\operatorname{rank}(J_v)=3
```

A translational singular configuration occurs when:

```math
\operatorname{rank}(J_v)<3
```

At such a configuration, the manipulator loses instantaneous Cartesian motion capability in at least one translational direction.

---

# Singular Value Decomposition

The project uses Singular Value Decomposition to analyze the translational Jacobian:

```math
J_v
=
U\Sigma V^T
```

where:

- `U` contains left singular vectors
- `V` contains right singular vectors
- `Σ` contains the singular values

For:

```math
J_v \in \mathbb{R}^{3\times6}
```

there are three translational singular values:

```math
\sigma_1,
\quad
\sigma_2,
\quad
\sigma_3
```

usually ordered as:

```math
\sigma_1
\geq
\sigma_2
\geq
\sigma_3
\geq
0
```

The smallest singular value is therefore:

```math
\sigma_{\min}
=
\sigma_3
```

---

# Minimum Singular Value

The minimum singular value is one of the principal numerical indicators used throughout the current control framework.

As:

```math
\sigma_{\min}
\rightarrow
0
```

the robot approaches a translational singularity.

At an exact rank-deficient translational singularity:

```math
\sigma_{\min}=0
```

In practical numerical calculations, values very close to zero indicate poor conditioning and proximity to singular behavior.

---

# Physical Interpretation

A small minimum singular value means that some Cartesian motion directions become difficult to generate through generalized joint motion.

This can lead to:

- Large generalized joint corrections
- Numerical sensitivity
- Poor inverse-kinematics conditioning
- Reduced Cartesian dexterity
- Slow or unstable iterative convergence
- Increased sensitivity to numerical errors

This is one of the main reasons why ordinary Jacobian inversion becomes problematic near singular configurations.

---

# Singular Values and Cartesian Motion

The singular values describe how generalized joint-space motion is mapped into Cartesian velocity space.

Conceptually:

```text
Large singular values
        ↓
Strong Cartesian motion capability

Small singular value
        ↓
Weak Cartesian motion capability

sigma_min → 0
        ↓
Loss of Cartesian motion direction
```

---

# Jacobian Rank

The numerical rank can be determined from the singular values.

A simplified interpretation is:

```math
\operatorname{rank}(J_v)
=
\#\left\{
\sigma_i > \varepsilon
\right\}
```

where:

```math
\varepsilon
```

is a numerical tolerance.

For the current position task:

```text
Rank = 3
→ regular translational configuration

Rank < 3
→ translational singularity
```

---

# Translational Manipulability

Another singularity-related metric implemented in the project is the translational manipulability measure.

It is defined as:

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

Using Singular Value Decomposition:

```math
w(q)
=
\sigma_1
\sigma_2
\sigma_3
```

Therefore, if one singular value approaches zero:

```math
w(q)\rightarrow0
```

This indicates reduced Cartesian dexterity.

---

# Interpretation of Manipulability

Large manipulability generally indicates that the manipulator can generate Cartesian velocity in multiple directions with relatively good local dexterity.

Low manipulability indicates that the local Cartesian motion capability is deteriorating.

Conceptually:

```text
High Manipulability
        ↓
Good Local Cartesian Dexterity

Low Manipulability
        ↓
Reduced Cartesian Dexterity

Manipulability → 0
        ↓
Translational Singularity
```

---

# Manipulability Result

The repository includes a manipulability experiment in which one robot joint is varied while the translational manipulability metric is evaluated.

![Manipulability](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/manipulability_vs_theta3.png)

This provides a visual representation of how Cartesian dexterity changes with robot configuration.

---

# Condition Number

Another useful Jacobian indicator is the condition number.

For a full-rank translational Jacobian, it can be expressed conceptually as:

```math
\kappa(J_v)
=
\frac{
\sigma_{\max}
}{
\sigma_{\min}
}
```

where:

```math
\sigma_{\max}
=
\sigma_1
```

and:

```math
\sigma_{\min}
=
\sigma_3
```

As:

```math
\sigma_{\min}\rightarrow0
```

the condition number becomes very large.

A large condition number indicates strong numerical sensitivity.

---

# Important Numerical Interpretation

A Jacobian can still have full translational rank while being poorly conditioned.

Therefore:

```text
Rank alone
```

is not sufficient for evaluating proximity to singularity.

For example:

```text
rank(Jv) = 3
```

may still occur while:

```math
\sigma_{\min}
```

is extremely small.

For this reason, the current control framework relies heavily on the minimum singular value.

---

# Current Singularity Metric

The main metric used by the inverse-kinematics controllers is:

```math
\sigma_{\min}(J_v)
```

The corresponding implementation is used by:

```text
src/singularity_avoidance.py
```

through the function:

```python
translational_sigma_min(q, d6)
```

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

# Singularity Detection

A configuration can be classified numerically using a singular-value tolerance.

Conceptually:

```math
\sigma_{\min}
\leq
\varepsilon
```

indicates a configuration that should be considered singular or numerically near-singular for the translational task.

The precise threshold depends on:

- Robot scaling
- Numerical precision
- Application requirements
- Controller sensitivity

---

# Near-Singular Configurations

The project does not treat singularity analysis only as a binary problem.

Instead, it also evaluates **proximity to singularity**.

This is important because control problems usually appear before an exact singularity is reached.

The progression can be interpreted as:

```text
Well-Conditioned Configuration
        ↓
sigma_min decreases
        ↓
Near-Singular Configuration
        ↓
sigma_min ≈ 0
        ↓
Translational Singularity
```

---

# Relationship to Damped Least Squares

Near singular configurations, the ordinary pseudoinverse can generate large generalized joint corrections.

The project therefore uses Damped Least Squares:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

The damping term:

```math
\lambda^2I
```

regularizes the inverse problem.

The generalized joint correction is:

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

---

# Relationship to Adaptive Damping

The damping coefficient is adapted according to the minimum singular value.

Conceptually:

```text
sigma_min large
        ↓
Small damping

sigma_min decreases
        ↓
Damping increases

Near singularity
        ↓
Strong numerical regularization
```

The adaptive damping module is:

```text
src/adaptive_damping.py
```

The current implementation uses a threshold:

```math
\sigma_{\text{threshold}}
```

to determine when increased damping is required.

---

# Adaptive Damping Principle

Far from singularity:

```math
\sigma_{\min}
\geq
\sigma_{\text{threshold}}
```

the damping approaches:

```math
\lambda_{\min}
```

Near singularity:

```math
\sigma_{\min}
<
\sigma_{\text{threshold}}
```

the damping increases toward:

```math
\lambda_{\max}
```

This improves numerical robustness.

---

# Singularity Avoidance

Damping improves numerical stability, but it does not actively move the robot away from singular configurations.

For this reason, the project also implements an explicit singularity-avoidance secondary objective.

The goal is to increase:

```math
\sigma_{\min}(J_v)
```

while continuing to solve the Cartesian position task.

---

# Minimum Singular Value Gradient

The singularity-avoidance controller estimates:

```math
\nabla_q
\sigma_{\min}
```

with respect to the generalized joint variables.

The generalized gradient is:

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

The gradient is estimated numerically using central finite differences.

---

# Numerical Gradient Estimation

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

The same principle is applied to the prismatic coordinate `d6`.

The resulting gradient provides a direction in generalized joint space that locally increases the minimum singular value.

---

# Singularity-Avoidance Direction

The normalized singularity direction can be represented conceptually as:

```math
g_s
=
\frac{
\nabla_q\sigma_{\min}
}{
\|
\nabla_q\sigma_{\min}
\|
}
```

The secondary singularity-avoidance command is then projected through the damped task-priority projector.

---

# Damped Task-Priority Projection

The current controller uses:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

The secondary correction is:

```math
\Delta q_s
=
N_\lambda g_s
```

The complete update can therefore be written conceptually as:

```math
\Delta q
=
\Delta q_{\text{primary}}
+
k_sN_\lambda g_s
```

where:

```math
k_s
```

is the singularity-avoidance gain.

---

# Activated Singularity Avoidance

The improved Multi-Objective IK controller does not apply singularity avoidance with full strength everywhere.

Instead, a continuous activation factor is used.

The secondary task becomes active when:

```math
\sigma_{\min}
<
\sigma_{\text{threshold}}
```

The activation approaches zero as the manipulator moves into a well-conditioned region.

Conceptually:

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

The singularity secondary command becomes:

```math
\Delta q_s
\propto
k_sa_sg_s
```

---

# Why Activation Is Useful

Without activation, singularity avoidance can remain active even when the robot is already far from singularity.

This may introduce unnecessary secondary motion.

The activation function therefore provides:

- Reduced unnecessary motion
- Better task prioritization
- More interpretable controller behavior
- Lower secondary-task interference

---

# Singularity Avoidance Experiment

A comparison was performed between:

```text
Adaptive DLS
```

and:

```text
Adaptive DLS
+
Singularity Avoidance
```

The selected initial configuration was very close to a translational singularity.

Initial value:

```text
sigma_min = 1.93697243e-05
```

---

# Experimental Result

For the evaluated scenario:

```text
ADAPTIVE DLS

Converged:
True

Iterations:
155

Final Cartesian error:
9.66617368e-05 m

Final sigma_min:
9.79932361e-01
```

With singularity avoidance:

```text
ADAPTIVE DLS + SINGULARITY AVOIDANCE

Converged:
True

Iterations:
33

Final Cartesian error:
9.63488618e-05 m

Final sigma_min:
9.94639769e-01
```

The singularity-avoidance secondary task was therefore active while Cartesian convergence was maintained in this experiment.

---

# Singularity Avoidance Results

The repository contains the following comparison figures:

```text
results/singularity_avoidance_sigma_min.png
results/singularity_avoidance_error.png
results/singularity_avoidance_activity.png
results/singularity_avoidance_path.png
```

Example:

![Singularity Avoidance Sigma Minimum](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/singularity_avoidance_sigma_min.png)

---

# Singularity Metric Along a Trajectory

The minimum singular value is also evaluated along joint-space trajectories.

For every trajectory configuration:

```math
q(t)
```

the project calculates:

```math
\sigma_{\min}
\left(
J_v(q(t))
\right)
```

This produces a trajectory-level singularity indicator.

Example result:

![Trajectory Sigma Minimum](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/trajectory_sigma_min.png)

---

# Trajectory-Level Interpretation

Monitoring only the start and end configurations is not sufficient.

A trajectory may begin and end in well-conditioned configurations but pass through a near-singular region.

Therefore:

```text
Start Configuration
        ↓
Trajectory
        ↓
Potential Near-Singularity
        ↓
Final Configuration
```

Singularity metrics should ideally be evaluated throughout the complete motion.

---

# Translational vs Geometric Singularity

The repository also implements a full geometric Jacobian:

```math
J_g
\in
\mathbb{R}^{6\times6}
```

However, an important distinction must be maintained.

The current control task is:

```math
p_e
\in
\mathbb{R}^{3}
```

and therefore uses:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

for inverse kinematics and singularity avoidance.

The existence of six joints does **not automatically prove** that the manipulator provides unrestricted six-dimensional Cartesian pose mobility.

A separate structural mobility analysis is required before interpreting:

```math
\operatorname{rank}(J_g)
```

as a universal full-pose singularity criterion.

---

# Important Research Note

For the current project, the most defensible singularity interpretation is:

```text
Translational Cartesian Task
        ↓
Translational Jacobian Jv
        ↓
Rank(Jv)
+
Singular Values
+
sigma_min
+
Manipulability
```

This is also consistent with the implemented position-control algorithms.

Full geometric Jacobian analysis can still be useful, but it should be interpreted separately from the current translational IK task.

---

# Current Implementation

Relevant source files include:

```text
src/jacobian.py
src/singularity.py
src/singularity_avoidance.py
src/adaptive_damping.py
src/multi_objective_ik.py
```

---

# Singularity-Related Functions

Important functions include:

```text
translational_jacobian()
translational_sigma_min()
sigma_min_gradient()
calculate_adaptive_damping()
adaptive_dls_pseudoinverse()
singularity_avoidance_step()
solve_position_ik_with_singularity_avoidance()
solve_multi_objective_ik()
```

---

# Testing

Relevant test files include:

```text
tests/test_jacobian.py
tests/test_singularity.py
tests/test_adaptive_damping.py
tests/test_singularity_avoidance.py
tests/test_multi_objective_ik.py
```

Run:

```bash
python -m pytest tests -v
```

---

# Research Workflow

The current singularity-analysis workflow can be summarized as:

```text
Forward Kinematics
        ↓
Translational Jacobian
        ↓
Singular Value Decomposition
        ↓
sigma_min
        ↓
Singularity Detection
        ↓
Adaptive Damping
        ↓
Singularity Avoidance
        ↓
Multi-Objective IK
```

---

# Future Extensions

Future singularity-related research may include:

- Analytical singularity classification
- Structural mobility analysis
- Symbolic Jacobian derivation
- Exact singularity manifolds
- Weighted manipulability measures
- Directional manipulability
- Dynamic manipulability
- Singularity-aware trajectory optimization
- Hierarchical task-priority methods
- Weighted pseudoinverses
- MATLAB symbolic validation
- MATLAB Robotics Toolbox comparison

---

# Related Wiki Pages

- [Jacobian Derivation](Jacobian-Derivation)
- [Damped Least Squares](Damped-Least-Squares)
- [Adaptive Damping](Adaptive-Damping)
- [Singularity Avoidance](Singularity-Avoidance)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Trajectory Analysis](Trajectory-Analysis)