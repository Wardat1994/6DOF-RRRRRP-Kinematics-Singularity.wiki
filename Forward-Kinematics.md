# Forward Kinematics

## Overview

Forward kinematics determines the position and orientation of the robot end-effector from the known joint variables.

For the RRRRRP manipulator, the generalized configuration consists of:

- Five revolute-joint angles
- One prismatic-joint displacement

The generalized joint vector is:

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

where:

- `θ1 ... θ5` are revolute-joint angles in radians
- `d6` is the final prismatic displacement in meters

Forward kinematics is implemented in:

```text
src/kinematics.py
```

---

# Kinematic Transformation Chain

The pose of the end-effector relative to the robot base is obtained by multiplying the individual Denavit–Hartenberg transformation matrices.

```math
{}^{0}T_6
=
{}^{0}T_1
{}^{1}T_2
{}^{2}T_3
{}^{3}T_4
{}^{4}T_5
{}^{5}T_6
```

The cumulative transformations are:

```math
{}^{0}T_2
=
{}^{0}T_1
{}^{1}T_2
```

```math
{}^{0}T_3
=
{}^{0}T_2
{}^{2}T_3
```

```math
{}^{0}T_4
=
{}^{0}T_3
{}^{3}T_4
```

```math
{}^{0}T_5
=
{}^{0}T_4
{}^{4}T_5
```

```math
{}^{0}T_6
=
{}^{0}T_5
{}^{5}T_6
```

---

# Individual Transformations

The current implementation constructs the following transformations:

```text
T01
T12
T23
T34
T45
T56
```

using the standard DH transformation function:

```text
dh_matrix()
```

The robot geometry is defined by:

```text
H  = 0.5 m
a2 = 1.0 m
a3 = 0.8 m
a4 = 0.6 m
```

The transformation matrices are generated as:

```python
T01 = dh_matrix(
    0.0,
    np.pi / 2,
    H,
    q[0]
)

T12 = dh_matrix(
    a2,
    0.0,
    0.0,
    q[1]
)

T23 = dh_matrix(
    a3,
    0.0,
    0.0,
    q[2]
)

T34 = dh_matrix(
    a4,
    0.0,
    0.0,
    q[3]
)

T45 = dh_matrix(
    0.0,
    -np.pi / 2,
    0.0,
    q[4]
)

T56 = dh_matrix(
    0.0,
    0.0,
    d6,
    0.0
)
```

---

# Homogeneous Transformation Matrix

Each homogeneous transformation has the general form:

```math
T =
\begin{bmatrix}
R & p \\
0 & 1
\end{bmatrix}
```

where:

```math
R \in \mathbb{R}^{3\times3}
```

is the rotation matrix, and:

```math
p \in \mathbb{R}^{3}
```

is the Cartesian position vector.

The complete end-effector transformation is:

```math
{}^{0}T_6 =
\begin{bmatrix}
R_0^6 & p_e \\
0 & 1
\end{bmatrix}
```

---

# End-Effector Position

The Cartesian end-effector position is extracted from the fourth column of the homogeneous transformation matrix:

```math
p_e =
{}^{0}T_6(1:3,4)
```

and is represented as:

```math
p_e =
\begin{bmatrix}
x \\
y \\
z
\end{bmatrix}
```

In Python:

```python
position = T06[:3, 3]
```

The result is expressed in meters.

---

# End-Effector Orientation

The orientation of the end-effector relative to the base is extracted from the upper-left `3 × 3` block of the transformation matrix.

```math
R_0^6 =
{}^{0}T_6(1:3,1:3)
```

In Python:

```python
rotation = T06[:3, :3]
```

The rotation matrix describes the orientation of frame 6 relative to frame 0.

---

# Complete End-Effector Pose

The current implementation provides:

```python
get_end_effector_pose(q, d6)
```

which returns:

```text
T06
position
rotation
```

The returned quantities are:

```math
T_{06} \in \mathbb{R}^{4\times4}
```

```math
p_e \in \mathbb{R}^{3}
```

```math
R_0^6 \in \mathbb{R}^{3\times3}
```

The Python implementation follows:

```python
T06 = forward_kinematics(q, d6)["T06"]

position = T06[:3, 3]

rotation = T06[:3, :3]
```

---

# Forward-Kinematics Function

The main function is:

```text
forward_kinematics(q, d6)
```

It receives:

```text
q = [θ1, θ2, θ3, θ4, θ5]
```

and:

```text
d6 = prismatic displacement
```

The input revolute-joint angles are expressed in radians.

The function returns a dictionary containing:

```text
T01
T02
T03
T04
T05
T06
```

These matrices represent the cumulative transformations from the base frame to each joint frame.

---

# Cumulative Transformations in Python

The cumulative transformations are calculated as:

```python
T02 = T01 @ T12

T03 = T02 @ T23

T04 = T03 @ T34

T05 = T04 @ T45

T06 = T05 @ T56
```

The matrix multiplication operator `@` is used to compose the transformations.

---

# Joint Cartesian Positions

The Cartesian position of each joint is extracted from the corresponding cumulative transformation.

The project implements:

```text
get_joint_positions(q, d6)
```

The robot base is defined as:

```math
p_0 =
\begin{bmatrix}
0 \\
0 \\
0
\end{bmatrix}
```

The remaining positions are:

```math
p_1 =
{}^{0}T_1(1:3,4)
```

```math
p_2 =
{}^{0}T_2(1:3,4)
```

```math
p_3 =
{}^{0}T_3(1:3,4)
```

```math
p_4 =
{}^{0}T_4(1:3,4)
```

```math
p_5 =
{}^{0}T_5(1:3,4)
```

```math
p_6 =
{}^{0}T_6(1:3,4)
```

where `p6` corresponds to the end-effector position.

---

# Joint-Position Array

The joint positions are returned as a matrix:

```math
P =
\begin{bmatrix}
p_0^T \\
p_1^T \\
p_2^T \\
p_3^T \\
p_4^T \\
p_5^T \\
p_6^T
\end{bmatrix}
```

Therefore:

```math
P \in \mathbb{R}^{7\times3}
```

The implementation is:

```python
return np.vstack([
    p0,
    p1,
    p2,
    p3,
    p4,
    p5,
    p6
])
```

These coordinates are used directly for robot visualization.

---

# Rotation Matrix Validation

A physically valid rotation matrix must satisfy two important properties.

## Orthogonality

```math
R^TR = I
```

## Unit Determinant

```math
\det(R)=1
```

The project implements:

```text
validate_rotation_matrix()
```

to verify both conditions numerically.

The orthogonality test is:

```python
R.T @ R
```

which should be approximately equal to:

```python
np.eye(3)
```

The determinant is calculated using:

```python
np.linalg.det(R)
```

and should be approximately equal to:

```text
1.0
```

---

# Numerical Tolerance

Because floating-point calculations contain small numerical errors, the validation uses a tolerance.

The default value is:

```text
1e-9
```

Therefore, the tests do not require exact symbolic equality but instead verify numerical equivalence within the specified tolerance.

---

# Example Robot Configuration

The current source file contains an example configuration:

```python
q = np.radians([
    -90,
    0,
    30,
    -15,
    0
])

d6 = 0.20
```

The complete end-effector pose can then be calculated using:

```python
T06, position, rotation = get_end_effector_pose(
    q,
    d6
)
```

---

# Example Output Quantities

The example produces:

```text
T06
```

which represents the complete homogeneous transformation,

```text
End-Effector Position [m]
```

which represents:

```math
[x,y,z]^T
```

and:

```text
End-Effector Rotation Matrix
```

which represents:

```math
R_0^6
```

The rotation matrix is also automatically checked for validity.

---

# Running the Forward-Kinematics Example

Run:

```bash
python examples/forward_kinematics_demo.py
```

The demonstration evaluates a robot configuration and reports the resulting transformation and Cartesian end-effector position.

---

# Forward Kinematics and Visualization

The intermediate joint positions calculated from forward kinematics are used by:

```text
src/visualization.py
```

to reconstruct the serial robot geometry in three dimensions.

Example result:

![3D Robot Configuration](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/robot_configuration.png)

The visualized link chain is generated directly from the transformation matrices rather than from an independent graphical model.

This ensures that the visualization remains consistent with the mathematical kinematic model.

---

# Forward Kinematics and Workspace Analysis

Forward kinematics is repeatedly evaluated during workspace generation.

For each sampled joint configuration:

```math
q^{(k)}
```

the corresponding Cartesian position is calculated:

```math
p_e^{(k)}
=
FK
\left(
q^{(k)}
\right)
```

The collection of Cartesian positions approximates the reachable workspace.

Therefore:

```text
Joint Configuration Sampling
        ↓
Forward Kinematics
        ↓
End-Effector Position
        ↓
Workspace Point Cloud
```

---

# Forward Kinematics and Jacobian Modeling

Forward kinematics also provides the frame origins and axes required for Jacobian construction.

For frame `i`:

```math
o_i
```

is extracted from the translation component, while:

```math
z_i
```

is extracted from the third column of the corresponding rotation matrix.

For a revolute joint:

```math
J_{v_i}
=
z_{i-1}
\times
\left(
o_6-o_{i-1}
\right)
```

Therefore, correct forward kinematics is essential for correct Jacobian computation.

---

# Forward Kinematics and Numerical Jacobian Validation

Forward kinematics is also used to independently validate the analytical Jacobian.

For each generalized coordinate:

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

This numerical derivative is compared with the corresponding analytical Jacobian column.

This provides an important verification that the forward-kinematics and differential-kinematics models are mutually consistent.

---

# Role in the Complete Control Framework

Forward kinematics is one of the fundamental components of the complete robotic control architecture.

```text
Joint Variables
      ↓
Forward Kinematics
      ↓
End-Effector Pose
      ↓
Jacobian
      ↓
Cartesian Error
      ↓
Inverse Kinematics
      ↓
Adaptive DLS
      ↓
Secondary Objectives
      ↓
Multi-Objective IK
```

Without accurate forward kinematics, the following components would also become inaccurate:

- Robot visualization
- Workspace generation
- Jacobian calculation
- Singularity analysis
- Manipulability
- Trajectory evaluation
- Inverse kinematics
- Singularity avoidance
- Joint-limit avoidance
- Multi-objective control
- Future obstacle avoidance

---

# Main Python Functions

The current forward-kinematics module contains:

```text
dh_matrix()
forward_kinematics()
get_joint_positions()
get_end_effector_pose()
validate_rotation_matrix()
```

---

# Related Source Files

```text
src/kinematics.py
src/visualization.py
src/workspace.py
src/jacobian.py
```

---

# Related Tests

```text
tests/test_kinematics.py
tests/test_jacobian.py
```

---

# Related Wiki Pages

- [Robot Architecture](Robot-Architecture)
- [Denavit–Hartenberg Model](Denavit-Hartenberg-Model)
- [Jacobian Derivation](Jacobian-Derivation)
- [Workspace Analysis](Workspace-Analysis)
- [Singularity Analysis](Singularity-Analysis)
- [Damped Least Squares](Damped-Least-Squares)