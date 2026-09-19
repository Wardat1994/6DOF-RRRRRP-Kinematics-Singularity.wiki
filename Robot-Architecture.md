# Robot Architecture

## Overview

The robotic system studied in this project is a **6-joint serial RRRRRP manipulator** composed of:

- Five revolute joints
- One prismatic joint
- A fixed base
- A serial kinematic chain
- A Cartesian end-effector

The joint sequence is:

```text
Base
 ↓
J1 — Revolute
 ↓
J2 — Revolute
 ↓
J3 — Revolute
 ↓
J4 — Revolute
 ↓
J5 — Revolute
 ↓
J6 — Prismatic
 ↓
End-Effector
```

The manipulator architecture can therefore be represented as:

```text
R - R - R - R - R - P
```

---

# Generalized Joint Coordinates

The robot configuration is represented by the generalized joint vector:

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

- `θ1` = Joint 1 angular position
- `θ2` = Joint 2 angular position
- `θ3` = Joint 3 angular position
- `θ4` = Joint 4 angular position
- `θ5` = Joint 5 angular position
- `d6` = Joint 6 prismatic displacement

The first five variables are expressed in **radians**, while the final prismatic displacement is expressed in **meters**.

---

# Joint Configuration

| Joint | Type | Generalized Variable | Motion |
|---|---|---|---|
| J1 | Revolute | θ1 | Rotation |
| J2 | Revolute | θ2 | Rotation |
| J3 | Revolute | θ3 | Rotation |
| J4 | Revolute | θ4 | Rotation |
| J5 | Revolute | θ5 | Rotation |
| J6 | Prismatic | d6 | Linear translation |

---

# Geometric Parameters

The current robot model uses the following geometric dimensions:

| Parameter | Value | Description |
|---|---:|---|
| H | 0.5 m | Base height |
| a2 | 1.0 m | Link associated with Joint 2 |
| a3 | 0.8 m | Link associated with Joint 3 |
| a4 | 0.6 m | Link associated with Joint 4 |
| d6 | Variable | Final prismatic displacement |

These parameters are used directly by the forward-kinematics implementation.

Main source file:

```text
src/kinematics.py
```

---

# Joint Limits

The implemented revolute-joint limits are:

| Joint | Minimum | Maximum |
|---|---:|---:|
| J1 | -180° | +180° |
| J2 | -90° | +90° |
| J3 | -90° | +90° |
| J4 | -90° | +90° |
| J5 | -90° | +90° |

The prismatic joint limits are:

| Joint | Minimum | Maximum |
|---|---:|---:|
| J6 | 0.03 m | 0.48 m |

In mathematical form:

```math
-\pi
\leq
\theta_1
\leq
\pi
```

and:

```math
-\frac{\pi}{2}
\leq
\theta_i
\leq
\frac{\pi}{2},
\qquad
i=2,3,4,5
```

For the prismatic joint:

```math
0.03
\leq
d_6
\leq
0.48
```

---

# Joint Types

## Revolute Joints

For joints J1–J5, the generalized coordinates are angular variables.

Their contribution to Cartesian velocity is determined using:

```math
J_{v_i}
=
z_{i-1}
\times
\left(
o_6-o_{i-1}
\right)
```

Their angular Jacobian contribution is:

```math
J_{\omega_i}
=
z_{i-1}
```

---

## Prismatic Joint

Joint J6 produces linear translation along its joint axis.

Its translational Jacobian contribution is:

```math
J_{v_6}=z_5
```

while its angular contribution is zero:

```math
J_{\omega_6}=0
```

---

# Kinematic Chain

The complete transformation chain is:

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

Each transformation describes the pose of one frame relative to the previous frame.

The complete chain determines the position and orientation of the end-effector relative to the base.

---

# End-Effector Pose

The end-effector homogeneous transformation is represented as:

```math
{}^{0}T_6
=
\begin{bmatrix}
R_0^6 & p_e \\
0 & 1
\end{bmatrix}
```

where:

```math
p_e =
\begin{bmatrix}
x \\
y \\
z
\end{bmatrix}
```

represents the Cartesian position of the end-effector.

`R₀⁶` represents the end-effector orientation relative to the robot base.

---

# Robot Visualization

The robot geometry can be visualized using:

```text
src/visualization.py
```

Run:

```bash
python examples/visualization_demo.py
```

Example result:

![Robot Configuration](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/robot_configuration.png)

---

# Position-Control Task

Although the manipulator contains six joints, the current inverse-kinematics and avoidance controllers primarily solve a **three-dimensional Cartesian position task**.

The controlled position is:

```math
p_e \in \mathbb{R}^{3}
```

and the corresponding translational Jacobian is:

```math
J_v \in \mathbb{R}^{3\times6}
```

This provides kinematic redundancy for Cartesian position control.

The available redundancy is later used for secondary objectives including:

- Singularity avoidance
- Joint-limit avoidance
- Protected joint safety margins
- Future obstacle avoidance

---

# Role in the Project

The robot architecture forms the foundation for all subsequent modules:

```text
Robot Architecture
        ↓
Denavit–Hartenberg Model
        ↓
Forward Kinematics
        ↓
Jacobian Modeling
        ↓
Singularity Analysis
        ↓
Inverse Kinematics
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

# Related Wiki Pages

- [Denavit–Hartenberg Model](Denavit-Hartenberg-Model)
- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Workspace Analysis](Workspace-Analysis)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)