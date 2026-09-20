# Testing and Validation

## Overview

Testing and validation are essential parts of this project because the inverse-kinematics and redundancy-resolution algorithms depend on several interconnected numerical models.

The validation framework currently includes:

- Automated unit tests
- Numerical Jacobian validation
- Forward-kinematics consistency checks
- Rotation-matrix validation
- Inverse-kinematics convergence tests
- Singularity-metric validation
- Adaptive damping tests
- Singularity-avoidance tests
- Joint-limit-avoidance tests
- Multi-Objective IK tests
- Continuous integration using GitHub Actions

The complete Python test suite is located in:

```text
tests/
```

---

# Testing Philosophy

The project follows the principle:

```text
Model
   ↓
Implementation
   ↓
Independent Numerical Check
   ↓
Automated Test
   ↓
Continuous Integration
```

This helps reduce the possibility of propagating modeling or implementation errors into later control algorithms.

---

# Test Directory

The current automated test suite includes:

```text
tests/test_kinematics.py
tests/test_jacobian.py
tests/test_singularity.py
tests/test_trajectory.py
tests/test_inverse_kinematics.py
tests/test_adaptive_damping.py
tests/test_singularity_avoidance.py
tests/test_joint_limit_avoidance.py
tests/test_multi_objective_ik.py
```

---

# Running the Complete Test Suite

From the repository root, run:

```bash
python -m pytest tests -v
```

The `-v` option enables verbose output so that every test is displayed individually.

---

# Running a Single Test Module

For example, to test only the kinematics module:

```bash
python -m pytest tests/test_kinematics.py -v
```

To test only the Jacobian implementation:

```bash
python -m pytest tests/test_jacobian.py -v
```

To test the Multi-Objective IK controller:

```bash
python -m pytest tests/test_multi_objective_ik.py -v
```

---

# Forward-Kinematics Validation

Forward kinematics is one of the most important components because nearly every later module depends on it.

Relevant test file:

```text
tests/test_kinematics.py
```

The tests verify properties such as:

- Correct transformation-matrix dimensions
- Correct end-effector pose dimensions
- Correct joint-position extraction
- Finite numerical outputs
- Valid rotation matrices
- Consistent homogeneous transformations

---

# Rotation-Matrix Validation

A valid rotation matrix must satisfy:

```math
R^TR
=
I
```

within numerical tolerance.

It should also satisfy:

```math
\det(R)
=
1
```

within numerical tolerance.

The project includes:

```text
validate_rotation_matrix()
```

to verify these properties.

---

# Why Rotation Validation Matters

An invalid rotation matrix may indicate:

- Incorrect DH parameters
- Incorrect transformation multiplication
- Numerical implementation errors
- Incorrect indexing
- Corrupted homogeneous transformations

Because the rotation matrix is part of:

```math
{}^0T_6
```

its validation provides an important consistency check for the forward-kinematics model.

---

# Jacobian Validation

Relevant test file:

```text
tests/test_jacobian.py
```

The analytical translational Jacobian is validated independently using central finite differences.

The analytical relationship is:

```math
v_e
=
J_v
\dot{q}
```

The numerical derivative for generalized coordinate `q_i` is approximated using:

```math
\frac{
\partial p_e
}{
\partial q_i
}
\approx
\frac{
p_e(q_i+\varepsilon)
-
p_e(q_i-\varepsilon)
}{
2\varepsilon
}
```

---

# Analytical vs Numerical Jacobian

For every generalized coordinate, the project compares:

```text
Analytical Jacobian Column
```

with:

```text
Finite-Difference Jacobian Column
```

The comparison provides an independent validation of the analytical Jacobian construction.

---

# Revolute-Joint Validation

For revolute joints:

```math
J_{v_i}
=
z_{i-1}
\times
\left(
o_6-o_{i-1}
\right)
```

The finite-difference calculation checks whether this analytical expression produces the same Cartesian derivative as forward-kinematics perturbation.

---

# Prismatic-Joint Validation

For the final prismatic joint:

```math
J_{v_6}
=
z_5
```

The numerical derivative is:

```math
\frac{
p_e(d_6+\varepsilon)
-
p_e(d_6-\varepsilon)
}{
2\varepsilon
}
```

The analytical and numerical results should agree within the selected numerical tolerance.

---

# Jacobian Dimensions

The project verifies the expected matrix dimensions.

Translational Jacobian:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

Angular Jacobian:

```math
J_\omega
\in
\mathbb{R}^{3\times6}
```

Geometric Jacobian:

```math
J_g
\in
\mathbb{R}^{6\times6}
```

---

# Prismatic Angular Contribution

Because Joint 6 is prismatic, its angular Jacobian contribution must be:

```math
J_{\omega_6}
=
\begin{bmatrix}
0 \\
0 \\
0
\end{bmatrix}
```

This behavior is also checked by the Jacobian tests.

---

# Singularity Analysis Tests

Relevant file:

```text
tests/test_singularity.py
```

The singularity module evaluates several Jacobian-related quantities.

Current validation includes checks for:

- Finite singular values
- Valid manipulability values
- Rank calculations
- Numerical consistency
- Valid singularity-related outputs

---

# Position-Control Interpretation

The current inverse-kinematics controller primarily uses:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

for a three-dimensional Cartesian position task.

Therefore, the most relevant controller singularity metric is:

```math
\sigma_{\min}(J_v)
```

A translational singular configuration satisfies:

```math
\operatorname{rank}(J_v)<3
```

---

# Important Geometric Jacobian Note

The repository also contains analysis functions for the full geometric Jacobian:

```math
J_g
\in
\mathbb{R}^{6\times6}
```

However, six joints alone do not guarantee unrestricted six-dimensional Cartesian pose controllability.

Therefore, full geometric Jacobian rank and determinant results should be interpreted separately from the validated three-dimensional Cartesian position-control task.

The current control framework primarily relies on translational Jacobian metrics.

---

# Trajectory Tests

Relevant file:

```text
tests/test_trajectory.py
```

Trajectory validation includes checks for:

- Correct trajectory dimensions
- Correct initial configuration
- Correct final configuration
- Valid interpolation
- Cartesian trajectory generation
- Finite trajectory values
- Path-length calculations

---

# Endpoint Validation

A generated joint-space trajectory should satisfy:

```math
q(0)=q_{\text{start}}
```

and:

```math
q(1)=q_{\text{final}}
```

The same principle applies to the prismatic coordinate:

```math
d_6(0)=d_{6,\text{start}}
```

and:

```math
d_6(1)=d_{6,\text{final}}
```

---

# Inverse-Kinematics Tests

Relevant file:

```text
tests/test_inverse_kinematics.py
```

The Damped Least Squares inverse-kinematics tests verify:

- Pseudoinverse dimensions
- Finite numerical values
- Error reduction
- Solver convergence
- Cartesian target accuracy
- Joint-limit compliance
- Valid output history

---

# Cartesian Accuracy

For a converged inverse-kinematics solution:

```math
e
=
p_d-p_e
```

The final Cartesian error must satisfy the configured numerical tolerance.

A common tolerance used in the current experiments is approximately:

```math
10^{-4}\text{ m}
```

---

# Adaptive Damping Tests

Relevant file:

```text
tests/test_adaptive_damping.py
```

The tests verify the behavior of:

```text
calculate_adaptive_damping()
```

and the Adaptive DLS solver.

---

# Damping Logic Validation

The expected behavior is:

```text
Well-conditioned Jacobian
        ↓
lambda approaches lambda_min
```

and:

```text
Near-singular Jacobian
        ↓
lambda increases
```

The tests verify that the adaptive damping function responds correctly to changes in:

```math
\sigma_{\min}
```

---

# Damping Bounds

The adaptive damping coefficient should remain within:

```math
\lambda_{\min}
\leq
\lambda
\leq
\lambda_{\max}
```

The current default values are:

```text
lambda_min = 1e-4
lambda_max = 0.20
```

---

# Singularity-Avoidance Tests

Relevant file:

```text
tests/test_singularity_avoidance.py
```

The validation includes:

- Minimum singular value calculation
- Gradient dimensions
- Finite gradient values
- Valid projected secondary correction
- Joint-limit compliance
- IK convergence
- Cartesian target accuracy
- Solver-history consistency

---

# Gradient Validation

The singularity gradient contains six components:

```math
\nabla_q\sigma_{\min}
\in
\mathbb{R}^{6}
```

corresponding to:

```text
theta1
theta2
theta3
theta4
theta5
d6
```

The test suite ensures that the numerical gradient is finite and dimensionally consistent.

---

# Joint-Limit-Avoidance Tests

Relevant file:

```text
tests/test_joint_limit_avoidance.py
```

The tests verify:

- Normalized generalized coordinates
- Joint-limit margin
- Joint-limit cost
- Avoidance direction
- Physical joint-limit compliance
- IK convergence
- Cartesian accuracy
- Solver-history consistency

---

# Normalized Coordinate Validation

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

Expected reference values are:

```text
Joint center
→ 0
```

```text
Upper limit
→ +1
```

```text
Lower limit
→ -1
```

These relationships provide simple test cases for the normalization implementation.

---

# Joint-Limit Margin Validation

The joint-limit margin is:

```math
m
=
\min_i
\left(
1-
|\bar{q}_i|
\right)
```

Expected behavior:

```text
Centered configuration
→ large margin

Near boundary
→ small margin

At physical boundary
→ margin ≈ 0
```

---

# Multi-Objective IK Tests

Relevant file:

```text
tests/test_multi_objective_ik.py
```

The Multi-Objective IK tests validate the integrated controller.

The integrated framework combines:

```text
Adaptive DLS
+
Singularity Avoidance
+
Joint-Limit Avoidance
+
Protected Joint Safety Bounds
```

---

# Multi-Objective Validation

Important validation targets include:

- Finite generalized updates
- Correct activation ranges
- Valid damping
- Valid singularity metrics
- Valid joint-limit metrics
- Protected joint-boundary compliance
- Cartesian convergence
- Consistent history lengths

---

# Activation Bounds

Singularity activation should satisfy:

```math
0
\leq
a_s
\leq
1
```

Joint-limit activation should satisfy:

```math
0
\leq
a_l
\leq
1
```

These bounded activation functions make the secondary-task behavior easier to validate.

---

# Protected Joint Safety Validation

The protected joint limits are generated using:

```python
protected_joint_limits()
```

For the current default:

```text
safety_margin = 0.05
```

the protected normalized region is approximately:

```math
|\bar{q}_i|
\leq
0.95
```

The controller constrains proposed states to this internal region.

---

# Numerical Validity

All major controller outputs should remain finite.

The test suite therefore checks for invalid values such as:

```text
NaN
Infinity
```

in important quantities including:

- Jacobians
- Singular values
- Damping
- Gradients
- Joint corrections
- Cartesian errors
- Joint-limit costs

---

# Continuous Integration

The repository includes a GitHub Actions workflow:

```text
.github/workflows/python-tests.yml
```

This workflow automatically runs the Python tests when relevant repository events occur.

---

# GitHub Actions Workflow

The current workflow performs the following sequence:

```text
Repository Event
        ↓
Ubuntu Runner
        ↓
Checkout Repository
        ↓
Set Up Python
        ↓
Install Dependencies
        ↓
Run Pytest
```

---

# Python Version

The current workflow uses:

```text
Python 3.12
```

---

# Dependency Installation

Dependencies are installed using:

```bash
pip install -r requirements.txt
```

The current main dependencies include:

```text
numpy
pytest
matplotlib
```

---

# Automated Test Command

GitHub Actions runs:

```bash
python -m pytest tests -v
```

This means the same test command can be used both locally and in the continuous-integration environment.

---

# Workflow Triggers

The automated workflow is configured for repository activity associated with the main development branch, including push and pull-request validation.

This helps detect regressions before changes are considered stable.

---

# Why Continuous Integration Matters

Continuous integration provides:

- Automatic regression detection
- Reproducible testing
- Independent execution environment
- Faster detection of broken changes
- Better research-code reliability
- Easier future collaboration

---

# Validation Layers

The project currently uses several validation layers:

```text
Layer 1
Mathematical formulation

Layer 2
Independent numerical checks

Layer 3
Automated unit tests

Layer 4
Example simulations

Layer 5
GitHub Actions continuous integration
```

Each layer addresses a different type of potential error.

---

# Model Validation vs Controller Validation

It is useful to distinguish:

```text
Model Validation
```

from:

```text
Controller Validation
```

Model validation includes:

- DH transformations
- Forward kinematics
- Rotation matrices
- Jacobian derivatives

Controller validation includes:

- DLS convergence
- Adaptive damping behavior
- Singularity avoidance
- Joint-limit avoidance
- Multi-Objective IK behavior

---

# Current Validation Scope

The current validation is primarily numerical and simulation-based.

It does not yet include:

- Experimental robot hardware
- Encoder measurements
- Real actuator dynamics
- Motor torque validation
- Sensor noise experiments
- Real-time timing tests
- Collision-sensor validation

These are potential future stages.

---

# MATLAB Validation

MATLAB validation is also planned as an independent modeling environment.

Future validation may include:

- MATLAB forward kinematics
- MATLAB Jacobian comparison
- Robotics Toolbox comparison
- Python vs MATLAB numerical comparison
- Symbolic transformation verification

See:

```text
MATLAB Validation
```

for the planned validation stage.

---

# Reproducibility

A reproducible research workflow should use:

```text
Version-controlled source code
+
Fixed dependencies
+
Automated tests
+
Stored result figures
+
Documented experiment parameters
```

The current repository already includes these core components.

---

# Recommended Validation Workflow

Before adding a new research feature:

```text
1. Implement the mathematical model

2. Add an independent numerical check

3. Add automated tests

4. Run the complete test suite

5. Run the corresponding demo

6. Inspect numerical results

7. Inspect generated plots

8. Commit source code and results

9. Confirm GitHub Actions passes
```

This workflow should also be followed when obstacle avoidance is added.

---

# Testing Future Obstacle Avoidance

The planned obstacle-avoidance implementation should include tests for:

- Point-to-obstacle distance
- Link-to-obstacle distance
- Collision detection
- Safety-distance enforcement
- Repulsive-gradient direction
- Finite obstacle-avoidance commands
- Cartesian tracking preservation
- Joint-limit compliance
- Singularity behavior
- Multi-objective integration

---

# Main Validation Files

```text
tests/test_kinematics.py
tests/test_jacobian.py
tests/test_singularity.py
tests/test_trajectory.py
tests/test_inverse_kinematics.py
tests/test_adaptive_damping.py
tests/test_singularity_avoidance.py
tests/test_joint_limit_avoidance.py
tests/test_multi_objective_ik.py

.github/workflows/python-tests.yml
```

---

# Related Wiki Pages

- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Singularity Analysis](Singularity-Analysis)
- [Damped Least Squares](Damped-Least-Squares)
- [Adaptive Damping](Adaptive-Damping)
- [Singularity Avoidance](Singularity-Avoidance)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [MATLAB Validation](MATLAB-Validation)