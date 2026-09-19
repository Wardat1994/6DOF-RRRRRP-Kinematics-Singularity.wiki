# Denavit–Hartenberg Model

## Overview

The RRRRRP manipulator is modeled using the **standard Denavit–Hartenberg convention**.

The Denavit–Hartenberg representation provides a systematic method for describing the geometric relationship between consecutive robot links.

Each joint transformation is defined using four parameters:

- `a_i` — link length
- `α_i` — link twist
- `d_i` — link offset
- `θ_i` — joint angle

For revolute joints, `θ_i` is variable.

For prismatic joints, `d_i` is variable.

---

# Standard DH Transformation

The homogeneous transformation from frame `i-1` to frame `i` is:

```math
{}^{i-1}T_i =
\begin{bmatrix}
\cos\theta_i &
-\sin\theta_i\cos\alpha_i &
\sin\theta_i\sin\alpha_i &
a_i\cos\theta_i
\\
\sin\theta_i &
\cos\theta_i\cos\alpha_i &
-\cos\theta_i\sin\alpha_i &
a_i\sin\theta_i
\\
0 &
\sin\alpha_i &
\cos\alpha_i &
d_i
\\
0 & 0 & 0 & 1
\end{bmatrix}
```

For compact notation:

```math
c_{\theta_i} = \cos\theta_i
```

```math
s_{\theta_i} = \sin\theta_i
```

```math
c_{\alpha_i} = \cos\alpha_i
```

```math
s_{\alpha_i} = \sin\alpha_i
```

---

# DH Parameter Table

The current robot uses the following DH parameters:

| Joint | aᵢ | αᵢ | dᵢ | θᵢ | Joint Type |
|---|---:|---:|---:|---:|---|
| J1 | 0 | π/2 | H | θ1 | Revolute |
| J2 | a2 | 0 | 0 | θ2 | Revolute |
| J3 | a3 | 0 | 0 | θ3 | Revolute |
| J4 | a4 | 0 | 0 | θ4 | Revolute |
| J5 | 0 | -π/2 | 0 | θ5 | Revolute |
| J6 | 0 | 0 | d6 | 0 | Prismatic |

The geometric constants are:

| Parameter | Value |
|---|---:|
| H | 0.5 m |
| a2 | 1.0 m |
| a3 | 0.8 m |
| a4 | 0.6 m |

The prismatic displacement satisfies:

```math
0.03
\leq
d_6
\leq
0.48
```

---

# Joint 1 Transformation

For Joint 1:

```math
a_1 = 0
```

```math
\alpha_1 = \frac{\pi}{2}
```

```math
d_1 = H
```

```math
\theta_1 = \theta_1
```

Therefore:

```math
{}^0T_1 =
\begin{bmatrix}
\cos\theta_1 &
0 &
\sin\theta_1 &
0
\\
\sin\theta_1 &
0 &
-\cos\theta_1 &
0
\\
0 &
1 &
0 &
H
\\
0 & 0 & 0 & 1
\end{bmatrix}
```

---

# Joint 2 Transformation

For Joint 2:

```math
a_2 = 1.0
```

```math
\alpha_2 = 0
```

```math
d_2 = 0
```

The transformation is:

```math
{}^1T_2 =
\begin{bmatrix}
\cos\theta_2 &
-\sin\theta_2 &
0 &
a_2\cos\theta_2
\\
\sin\theta_2 &
\cos\theta_2 &
0 &
a_2\sin\theta_2
\\
0 & 0 & 1 & 0
\\
0 & 0 & 0 & 1
\end{bmatrix}
```

---

# Joint 3 Transformation

For Joint 3:

```math
a_3 = 0.8
```

```math
\alpha_3 = 0
```

```math
d_3 = 0
```

Therefore:

```math
{}^2T_3 =
\begin{bmatrix}
\cos\theta_3 &
-\sin\theta_3 &
0 &
a_3\cos\theta_3
\\
\sin\theta_3 &
\cos\theta_3 &
0 &
a_3\sin\theta_3
\\
0 & 0 & 1 & 0
\\
0 & 0 & 0 & 1
\end{bmatrix}
```

---

# Joint 4 Transformation

For Joint 4:

```math
a_4 = 0.6
```

```math
\alpha_4 = 0
```

```math
d_4 = 0
```

The transformation is:

```math
{}^3T_4 =
\begin{bmatrix}
\cos\theta_4 &
-\sin\theta_4 &
0 &
a_4\cos\theta_4
\\
\sin\theta_4 &
\cos\theta_4 &
0 &
a_4\sin\theta_4
\\
0 & 0 & 1 & 0
\\
0 & 0 & 0 & 1
\end{bmatrix}
```

---

# Joint 5 Transformation

For Joint 5:

```math
a_5 = 0
```

```math
\alpha_5 = -\frac{\pi}{2}
```

```math
d_5 = 0
```

The transformation becomes:

```math
{}^4T_5 =
\begin{bmatrix}
\cos\theta_5 &
0 &
-\sin\theta_5 &
0
\\
\sin\theta_5 &
0 &
\cos\theta_5 &
0
\\
0 &
-1 &
0 &
0
\\
0 & 0 & 0 & 1
\end{bmatrix}
```

---

# Joint 6 Transformation

Joint 6 is prismatic.

Its variable is:

```math
d_6
```

with:

```math
\theta_6 = 0
```

```math
a_6 = 0
```

```math
\alpha_6 = 0
```

Therefore:

```math
{}^5T_6 =
\begin{bmatrix}
1 & 0 & 0 & 0
\\
0 & 1 & 0 & 0
\\
0 & 0 & 1 & d_6
\\
0 & 0 & 0 & 1
\end{bmatrix}
```

The final joint therefore produces pure linear translation along the local `z5` axis.

---

# Complete Kinematic Transformation

The transformation from the robot base to the end-effector is obtained by multiplying all six transformations:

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

This transformation contains both the end-effector orientation and position:

```math
{}^0T_6 =
\begin{bmatrix}
R_0^6 & p_e
\\
0 & 1
\end{bmatrix}
```

where:

```math
R_0^6
\in
\mathbb{R}^{3\times3}
```

is the rotation matrix, and:

```math
p_e =
\begin{bmatrix}
x \\
y \\
z
\end{bmatrix}
```

is the Cartesian end-effector position.

---

# Intermediate Transformations

The cumulative transformations are:

```math
{}^0T_1
```

```math
{}^0T_2
=
{}^0T_1
{}^1T_2
```

```math
{}^0T_3
=
{}^0T_2
{}^2T_3
```

```math
{}^0T_4
=
{}^0T_3
{}^3T_4
```

```math
{}^0T_5
=
{}^0T_4
{}^4T_5
```

```math
{}^0T_6
=
{}^0T_5
{}^5T_6
```

These intermediate transformations are important because they are later used to calculate:

- Joint positions
- Joint axes
- Jacobian columns
- Robot visualization
- End-effector pose
- Singularity metrics
- Inverse kinematics

---

# Frame Origins and Axes

For each cumulative transformation:

```math
{}^0T_i
```

the joint-frame origin is obtained from the fourth column:

```math
o_i =
{}^0T_i[0:3,3]
```

The local `z` axis is obtained from the third column of the rotation matrix:

```math
z_i =
{}^0T_i[0:3,2]
```

These quantities are fundamental for Jacobian construction.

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

For the prismatic joint:

```math
J_{v_6}=z_5
```

---

# Python Implementation

The DH transformation is implemented in:

```text
src/kinematics.py
```

The core function is:

```text
dh_matrix()
```

The forward-kinematics function uses the six DH transformations:

```text
forward_kinematics()
```

The implemented chain is equivalent to:

```python
T01 = dh_matrix(0, np.pi / 2, H, q[0])

T12 = dh_matrix(a2, 0, 0, q[1])

T23 = dh_matrix(a3, 0, 0, q[2])

T34 = dh_matrix(a4, 0, 0, q[3])

T45 = dh_matrix(0, -np.pi / 2, 0, q[4])

T56 = dh_matrix(0, 0, d6, 0)
```

---

# Why DH Modeling Is Important

The DH representation provides the mathematical foundation for:

```text
DH Parameters
      ↓
Transformation Matrices
      ↓
Forward Kinematics
      ↓
Frame Origins and Axes
      ↓
Jacobian
      ↓
Singularity Analysis
      ↓
Inverse Kinematics
      ↓
Multi-Objective Control
```

Any error in the DH model would propagate to all later stages of the project.

For this reason, the transformation matrices and forward-kinematics model are validated using automated tests.

---

# Related Source Files

```text
src/kinematics.py
src/jacobian.py
tests/test_kinematics.py
tests/test_jacobian.py
```

---

# Related Wiki Pages

- [Robot Architecture](Robot-Architecture)
- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Singularity Analysis](Singularity-Analysis)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)