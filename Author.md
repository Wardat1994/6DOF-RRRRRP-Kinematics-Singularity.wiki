# Author

## Mohammad Yasin Alwardat

Researcher in robotics, robotic manipulators, kinematic modeling, motion planning, and intelligent control.

This repository is part of an ongoing research effort focused on the modeling and control of serial robotic manipulators, with particular emphasis on redundancy resolution, singularity avoidance, joint-limit handling, and constraint-aware motion generation.

---

# Research Focus

Current research interests include:

- Robotic manipulator kinematics
- Forward and inverse kinematics
- Jacobian-based control
- Singularity analysis and avoidance
- Damped Least Squares methods
- Adaptive damping
- Redundancy resolution
- Joint-limit avoidance
- Multi-objective inverse kinematics
- Constraint-aware motion planning
- Trajectory optimization
- Obstacle avoidance
- Intelligent robotic control
- Experimental validation using Python and MATLAB

---

# Current Research Project

The current project investigates a:

```text
6-Joint RRRRRP Serial Manipulator
```

with:

```text
5 Revolute Joints
+
1 Prismatic Joint
```

The research framework currently includes:

```text
Robot Modeling
        ↓
Forward Kinematics
        ↓
Jacobian Modeling
        ↓
Singularity Analysis
        ↓
Damped Least Squares IK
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
```

The next planned research stage is:

```text
Obstacle Avoidance
```

---

# Research Methodology

The project follows an incremental research methodology:

```text
Mathematical Formulation
        ↓
Numerical Implementation
        ↓
Independent Validation
        ↓
Automated Testing
        ↓
Experimental Comparison
        ↓
Scientific Documentation
```

This approach is intended to keep the mathematical model, software implementation, and numerical results traceable.

---

# Programming and Simulation

The current project primarily uses:

```text
Python
NumPy
Matplotlib
Pytest
GitHub Actions
```

MATLAB validation is also planned as an independent numerical verification environment.

Future validation may include:

```text
MATLAB
MATLAB Robotics Toolbox
Experimental robotic hardware
```

---

# Current Technical Interests

## Kinematic Modeling

Research includes:

```text
Denavit–Hartenberg modeling
Homogeneous transformations
Forward kinematics
Differential kinematics
Jacobian derivation
Workspace analysis
```

---

## Singularity Analysis

The current position-control framework focuses primarily on:

```math
J_v \in \mathbb{R}^{3\times6}
```

and evaluates:

```text
Jacobian rank
Singular values
Minimum singular value
Translational manipulability
```

---

## Inverse Kinematics

The inverse-kinematics research includes:

```text
Damped Least Squares
Adaptive Damping
Iterative Cartesian Position Control
Redundancy Resolution
```

The primary correction is based on:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
```

---

## Singularity Avoidance

The controller uses:

```math
\sigma_{\min}(J_v)
```

as an indicator of translational singularity proximity.

The secondary objective estimates:

```math
\nabla_q\sigma_{\min}
```

to move the robot toward better-conditioned configurations.

---

## Joint-Limit Avoidance

Joint-limit handling includes:

```text
Normalized Joint Coordinates
Joint-Limit Margin
Joint-Limit Cost
Joint-Limit Activation
Adaptive Avoidance Strength
Protected Joint Safety Bounds
```

---

## Multi-Objective Inverse Kinematics

The current integrated controller combines:

```text
Cartesian Position Tracking
+
Adaptive Damped Least Squares
+
Singularity Avoidance
+
Joint-Limit Avoidance
+
Protected Joint Safety Bounds
```

The current research architecture provides the foundation for future obstacle-aware robotic motion.

---

# Future Research

Planned research directions include:

- Obstacle avoidance
- Link-obstacle collision detection
- Self-collision avoidance
- Multiple obstacle environments
- Hierarchical task-priority control
- Weighted pseudoinverses
- Quadratic Programming
- Velocity constraints
- Acceleration constraints
- Trajectory optimization
- Dynamic modeling
- MATLAB validation
- Robotics Toolbox comparison
- Hardware implementation
- Real-time robotic control

---

# Research Goal

The long-term research objective is to develop a unified constraint-aware robotic control framework capable of simultaneously handling:

```text
Cartesian Tracking
+
Singularity Avoidance
+
Joint-Limit Avoidance
+
Obstacle Avoidance
+
Safety Constraints
```

while maintaining numerical stability and practical computational efficiency.

---

# GitHub

GitHub profile:

```text
https://github.com/Wardat1994
```

Project repository:

```text
https://github.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity
```

---

# Project Citation

The software project may currently be referenced as:

```text
Alwardat, M. Y. (2026).
6-Joint RRRRRP Robotic Manipulator:
Kinematics, Singularity Analysis, and Multi-Objective Inverse Kinematics.
GitHub repository.
```

See:

[Publications and Citation](Publications-and-Citation)

for detailed citation information.

---

# Related Wiki Pages

- [Home](Home)
- [Robot Architecture](Robot-Architecture)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Experimental Results](Experimental-Results)
- [Research Notes and Limitations](Research-Notes-and-Limitations)
- [Development History](Development-History)
- [Publications and Citation](Publications-and-Citation)