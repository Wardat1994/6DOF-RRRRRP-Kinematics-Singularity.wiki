# MATLAB Validation

## Status

```text
Planned / Independent Validation Stage
```

MATLAB validation is intended to provide an independent numerical environment for checking the Python implementation of the RRRRRP manipulator.

The main purpose is not to replace the Python implementation, but to verify important mathematical and numerical results using a second platform.

The planned comparison includes:

```text
Python
vs
MATLAB
```

for:

- Forward kinematics
- Homogeneous transformations
- End-effector position
- End-effector orientation
- Jacobian matrices
- Singular values
- Manipulability
- Selected inverse-kinematics results
- Trajectory calculations

---

# Why MATLAB Validation Is Important

The current project already includes automated Python tests and numerical finite-difference validation.

However, an independent implementation in MATLAB provides another validation layer.

The general validation strategy is:

```text
Mathematical Model
        ↓
Python Implementation
        ↓
Python Automated Tests
        ↓
Independent MATLAB Implementation
        ↓
Numerical Comparison
```

Agreement between independent implementations increases confidence in the model.

---

# Robot Model

The manipulator architecture is:

```text
R - R - R - R - R - P
```

with:

```text
5 Revolute Joints
+
1 Prismatic Joint
```

The generalized coordinates are:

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

---

# Geometric Parameters

The current geometric parameters are:

| Parameter | Value |
|---|---:|
| H | 0.5 m |
| a2 | 1.0 m |
| a3 | 0.8 m |
| a4 | 0.6 m |

The final prismatic displacement is variable:

```math
0.03
\leq
d_6
\leq
0.48
```

---

# DH Parameters

The standard Denavit–Hartenberg table is:

| Joint | aᵢ | αᵢ | dᵢ | θᵢ | Type |
|---|---:|---:|---:|---:|---|
| J1 | 0 | π/2 | H | θ1 | Revolute |
| J2 | a2 | 0 | 0 | θ2 | Revolute |
| J3 | a3 | 0 | 0 | θ3 | Revolute |
| J4 | a4 | 0 | 0 | θ4 | Revolute |
| J5 | 0 | -π/2 | 0 | θ5 | Revolute |
| J6 | 0 | 0 | d6 | 0 | Prismatic |

The MATLAB model must use exactly the same convention as the Python implementation.

---

# Important Convention Requirement

Before comparing results, both environments must use the same:

```text
DH convention
Coordinate frames
Angle units
Length units
Joint ordering
Transformation multiplication order
```

Otherwise, two mathematically correct models may produce different matrices because of different frame conventions.

The current project uses:

```text
Standard DH Convention
```

and SI units:

```text
Angles:
radians

Lengths:
meters
```

---

# MATLAB DH Transformation

The standard DH matrix can be implemented in MATLAB as:

```matlab
function T = dh_matrix(a, alpha, d, theta)

    T = [
        cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
        sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
        0,           sin(alpha),             cos(alpha),            d;
        0,           0,                      0,                     1
    ];

end
```

This should correspond directly to the Python:

```text
dh_matrix()
```

implementation.

---

# MATLAB Forward Kinematics

The individual transformations should be created as:

```matlab
T01 = dh_matrix(0, pi/2, H, q(1));

T12 = dh_matrix(a2, 0, 0, q(2));

T23 = dh_matrix(a3, 0, 0, q(3));

T34 = dh_matrix(a4, 0, 0, q(4));

T45 = dh_matrix(0, -pi/2, 0, q(5));

T56 = dh_matrix(0, 0, d6, 0);
```

The final transformation is:

```matlab
T06 = T01 * T12 * T23 * T34 * T45 * T56;
```

Mathematically:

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

---

# Forward-Kinematics Comparison

The first MATLAB validation should compare:

```text
Python T01
vs
MATLAB T01
```

then:

```text
Python T02
vs
MATLAB T02
```

and continue until:

```text
Python T06
vs
MATLAB T06
```

The comparison should not be limited to only the final end-effector position.

Checking intermediate transformations helps identify exactly where an implementation mismatch occurs.

---

# Numerical Matrix Error

For a transformation matrix comparison, the numerical difference can be calculated as:

```math
E_T
=
T_{\text{Python}}
-
T_{\text{MATLAB}}
```

A scalar error can be calculated using:

```math
\|E_T\|_F
```

where:

```math
\|\cdot\|_F
```

is the Frobenius norm.

The expected value should be close to numerical floating-point precision when the implementations are equivalent.

---

# End-Effector Position Validation

The end-effector position is:

```math
p_e =
{}^0T_6(1:3,4)
```

in MATLAB notation.

The comparison should evaluate:

```math
e_p
=
p_{\text{Python}}
-
p_{\text{MATLAB}}
```

The position error norm is:

```math
\|e_p\|
```

---

# End-Effector Orientation Validation

The rotation matrix is:

```math
R_0^6
=
{}^0T_6(1:3,1:3)
```

The MATLAB implementation should verify:

```math
R^TR
\approx
I
```

and:

```math
\det(R)
\approx
1
```

This should be compared with the Python rotation-matrix validation.

---

# Representative Configuration

A useful initial validation configuration is:

```text
theta1 = -90°
theta2 =   0°
theta3 =  30°
theta4 = -15°
theta5 =   0°

d6 = 0.20 m
```

In MATLAB:

```matlab
q = deg2rad([
    -90
    0
    30
    -15
    0
]);

d6 = 0.20;
```

This is also a representative configuration used in the project.

---

# Joint Position Validation

The origin of each cumulative frame is extracted from:

```matlab
T(1:3,4)
```

The complete sequence should be compared:

```text
o0
o1
o2
o3
o4
o5
o6
```

between Python and MATLAB.

This validates the geometry used by:

- Robot visualization
- Jacobian computation
- Link geometry
- Future obstacle avoidance

---

# Jacobian Validation

The next validation stage is the translational Jacobian:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

For revolute joints:

```math
J_{v_i}
=
z_{i-1}
\times
(o_6-o_{i-1})
```

For Joint 6:

```math
J_{v_6}
=
z_5
```

---

# MATLAB Translational Jacobian

Conceptually:

```matlab
Jv = zeros(3,6);

Jv(:,1) = cross(z0, o6 - o0);
Jv(:,2) = cross(z1, o6 - o1);
Jv(:,3) = cross(z2, o6 - o2);
Jv(:,4) = cross(z3, o6 - o3);
Jv(:,5) = cross(z4, o6 - o4);
Jv(:,6) = z5;
```

This should be compared directly with:

```text
translational_jacobian()
```

from:

```text
src/jacobian.py
```

---

# Angular Jacobian

For revolute joints:

```math
J_{\omega_i}
=
z_{i-1}
```

For the prismatic joint:

```math
J_{\omega_6}
=
0
```

The MATLAB implementation becomes conceptually:

```matlab
Jw = [
    z0, z1, z2, z3, z4, zeros(3,1)
];
```

---

# Geometric Jacobian

The complete geometric Jacobian is:

```math
J_g =
\begin{bmatrix}
J_v \\
J_\omega
\end{bmatrix}
```

In MATLAB:

```matlab
Jg = [
    Jv;
    Jw
];
```

This can be numerically compared with the Python implementation.

---

# Important Geometric Rank Note

The current research primarily solves a three-dimensional Cartesian position task.

Therefore, the principal validated matrix for the controller is:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

The full geometric Jacobian should not automatically be interpreted as providing unrestricted six-dimensional Cartesian mobility merely because it is:

```math
6\times6
```

A structural mobility analysis is still required for strong full-pose conclusions.

---

# Finite-Difference Validation in MATLAB

MATLAB can independently validate the translational Jacobian using finite differences.

For generalized coordinate:

```math
q_i
```

calculate:

```math
J_{v_i}^{num}
\approx
\frac{
p(q_i+\varepsilon)
-
p(q_i-\varepsilon)
}{
2\varepsilon
}
```

This gives three validation layers:

```text
Python Analytical Jacobian
MATLAB Analytical Jacobian
MATLAB Numerical Jacobian
```

---

# Singular Value Validation

The translational Jacobian singular values can be calculated in MATLAB using:

```matlab
sigma = svd(Jv);
```

The minimum singular value is:

```matlab
sigma_min = min(sigma);
```

This should be compared with the Python:

```text
sigma_min
```

value for identical robot configurations.

---

# Manipulability Validation

The translational manipulability is:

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

MATLAB:

```matlab
w = sqrt(det(Jv * Jv.'));
```

The result can also be compared with:

```matlab
prod(svd(Jv))
```

because:

```math
w
=
\sigma_1
\sigma_2
\sigma_3
```

for the translational Jacobian.

---

# Rank Validation

MATLAB provides:

```matlab
rank(Jv)
```

For a regular translational configuration:

```text
rank(Jv) = 3
```

A translational singularity occurs when:

```text
rank(Jv) < 3
```

Numerical rank depends on tolerance, so MATLAB and Python tolerance settings should be considered during comparison.

---

# Python vs MATLAB Comparison Table

A useful validation report should contain a table such as:

| Quantity | Python | MATLAB | Difference |
|---|---:|---:|---:|
| x | value | value | error |
| y | value | value | error |
| z | value | value | error |
| sigma_min | value | value | error |
| Manipulability | value | value | error |
| Rank(Jv) | value | value | — |

The exact values should only be inserted after the MATLAB experiments are actually executed.

---

# Multiple Configuration Validation

Validation should not use only one robot configuration.

Recommended test categories include:

```text
1. Nominal configuration

2. Near-singular configuration

3. Configuration near joint limits

4. Random valid configurations

5. Prismatic joint near minimum

6. Prismatic joint near maximum
```

This reduces the chance of validating only a special case.

---

# Randomized Cross-Validation

A stronger experiment can generate:

```text
N random valid configurations
```

and compare Python and MATLAB automatically.

For each sample:

```math
q_k,d_{6,k}
```

calculate:

```text
Python FK
MATLAB FK
Python Jv
MATLAB Jv
Python sigma_min
MATLAB sigma_min
```

Then calculate maximum and mean errors.

---

# Suggested Error Metrics

For transformation matrices:

```math
E_T
=
\|T_P-T_M\|_F
```

For Cartesian position:

```math
E_p
=
\|p_P-p_M\|
```

For Jacobian:

```math
E_J
=
\|J_P-J_M\|_F
```

For minimum singular value:

```math
E_\sigma
=
|
\sigma_{\min,P}
-
\sigma_{\min,M}
|
```

---

# Validation Tolerance

Because both environments use floating-point arithmetic, exact bitwise equality is generally unnecessary.

A tolerance such as:

```text
1e-10
```

or:

```text
1e-8
```

may be appropriate for many direct numerical comparisons, depending on the calculation.

The actual tolerance should be reported with the experiment.

---

# MATLAB Robotics Toolbox

A later validation stage may use MATLAB robotics functionality or a compatible robotics toolbox to construct an independent robot model.

The purpose would be to compare:

```text
Custom DH implementation
```

with:

```text
Independent toolbox model
```

This is stronger than simply translating the same custom equations from Python into MATLAB.

---

# Toolbox Validation Goal

The desired validation structure is:

```text
Custom Python Model
        ↕
Custom MATLAB Model
        ↕
Independent Robotics Toolbox Model
```

Agreement among all three would provide stronger evidence for the robot model.

---

# Toolbox Convention Warning

Robotics tools may use different:

- DH conventions
- Joint-frame definitions
- Base transforms
- Tool transforms
- Joint offsets

Therefore, robot definitions must be made equivalent before numerical comparison.

---

# Inverse Kinematics Validation

After kinematics and Jacobians are validated, selected DLS results can be reproduced in MATLAB.

The DLS equation is:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

The correction is:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
```

The same:

```text
Initial configuration
Target position
Damping
Step size
Tolerance
Maximum iterations
```

must be used in both environments.

---

# Adaptive Damping Validation

The current adaptive damping law can also be reproduced in MATLAB.

The comparison should verify:

```text
sigma_min
lambda
Cartesian error
Iteration count
Final configuration
```

for identical initial conditions.

---

# Singularity Avoidance Validation

A later validation stage may reproduce:

```math
\nabla_q\sigma_{\min}
```

using finite differences in MATLAB.

The comparison should include:

```text
Gradient components
Gradient direction
Projected secondary command
sigma_min history
Cartesian error history
```

---

# Joint-Limit Avoidance Validation

The MATLAB implementation should reproduce:

```text
Normalized joint coordinates
Joint-limit margin
Joint-limit cost
Avoidance direction
```

before attempting complete controller comparison.

This allows each component to be validated independently.

---

# Multi-Objective IK Validation

The final MATLAB validation stage can reproduce the full controller:

```text
Adaptive DLS
+
Singularity Avoidance
+
Joint-Limit Avoidance
+
Protected Joint Safety Bounds
```

For a fair comparison, both implementations must use identical:

```text
Controller gains
Thresholds
Safety margin
Initial configuration
Target position
Iteration limits
Step limits
```

---

# Validation Order

The recommended order is:

```text
Stage 1
DH Matrix

Stage 2
Forward Kinematics

Stage 3
Joint Positions

Stage 4
Translational Jacobian

Stage 5
Finite-Difference Jacobian

Stage 6
Singular Values

Stage 7
Manipulability

Stage 8
DLS Inverse Kinematics

Stage 9
Adaptive Damping

Stage 10
Secondary Objectives

Stage 11
Multi-Objective IK
```

Each stage should be validated before moving to the next.

---

# Why Incremental Validation Matters

If the final controller produces different Python and MATLAB results, debugging the entire system simultaneously would be difficult.

Incremental validation allows discrepancies to be isolated.

For example:

```text
If T06 already differs
→ do not continue to Jacobian validation
```

Similarly:

```text
If Jv differs
→ do not compare IK results yet
```

---

# Planned MATLAB Files

A future MATLAB directory may be organized as:

```text
matlab/
├── dh_matrix.m
├── forward_kinematics.m
├── translational_jacobian.m
├── geometric_jacobian.m
├── singularity_metrics.m
├── inverse_kinematics_dls.m
├── adaptive_damping.m
└── validation_demo.m
```

These files should be added only when the MATLAB implementation is actually developed.

---

# Planned Validation Results

Potential future comparison figures include:

```text
results/python_matlab_fk_error.png
results/python_matlab_jacobian_error.png
results/python_matlab_sigma_comparison.png
results/python_matlab_ik_comparison.png
```

These files should not be listed as completed results until they have actually been generated.

---

# Current Validation Status

Currently available:

```text
✅ Python forward-kinematics tests
✅ Python Jacobian tests
✅ Numerical finite-difference Jacobian validation
✅ Python IK tests
✅ Adaptive damping tests
✅ Singularity-avoidance tests
✅ Joint-limit-avoidance tests
✅ Multi-Objective IK tests
✅ GitHub Actions
```

Planned:

```text
🔄 Independent MATLAB forward kinematics
🔄 MATLAB Jacobian validation
🔄 Python-MATLAB numerical comparison
🔄 Robotics Toolbox comparison
🔄 MATLAB IK validation
```

---

# Research Value

Independent MATLAB validation can strengthen future:

- Thesis documentation
- Research publications
- Methodology sections
- Reproducibility claims
- Algorithm verification
- Comparative experiments

The most valuable result will be quantitative agreement between independently implemented models.

---

# Related Wiki Pages

- [Denavit-Hartenberg Model](Denavit-Hartenberg-Model)
- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Singularity Analysis](Singularity-Analysis)
- [Damped Least Squares](Damped-Least-Squares)
- [Testing and Validation](Testing-and-Validation)
- [Research Notes and Limitations](Research-Notes-and-Limitations)