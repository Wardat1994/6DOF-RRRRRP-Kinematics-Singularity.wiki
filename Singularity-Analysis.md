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