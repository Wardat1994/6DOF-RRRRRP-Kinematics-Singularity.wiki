# 6-Joint RRRRRP Robotic Manipulator Wiki

Welcome to the technical documentation for the **6-Joint RRRRRP Robotic Manipulator** research project.

This project focuses on the kinematic modeling, numerical analysis, inverse kinematics, singularity avoidance, joint-limit avoidance, and multi-objective control of a serial manipulator composed of five revolute joints and one prismatic joint.

---

## Project Overview

The current implementation includes:

- Denavit–Hartenberg modeling
- Forward kinematics
- 3D robot visualization
- Reachable workspace analysis
- Translational and geometric Jacobians
- Numerical Jacobian validation
- Singularity analysis
- Translational manipulability
- Joint-space trajectory generation
- Cartesian trajectory analysis
- Damped Least Squares inverse kinematics
- Adaptive damping
- Singularity avoidance
- Joint-limit avoidance
- Multi-objective inverse kinematics
- Protected joint safety margins
- Automated testing with Pytest
- Continuous integration using GitHub Actions

---

## Robot Configuration

The robot uses the following joint structure:

```text
R - R - R - R - R - P
```

where:

- J1–J5 are revolute joints
- J6 is a prismatic joint

The generalized joint vector is:

```math
q =
[\theta_1,\theta_2,\theta_3,\theta_4,\theta_5,d_6]^T
```

---

## Wiki Documentation

### Robot Modeling

- [Robot Architecture](Robot-Architecture)
- [Denavit–Hartenberg Model](Denavit-Hartenberg-Model)
- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Workspace Analysis](Workspace-Analysis)

### Kinematic Analysis

- [Singularity Analysis](Singularity-Analysis)
- [Trajectory Analysis](Trajectory-Analysis)

### Inverse Kinematics and Control

- [Damped Least Squares](Damped-Least-Squares)
- [Adaptive Damping](Adaptive-Damping)
- [Singularity Avoidance](Singularity-Avoidance)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Protected Joint Safety Margin](Protected-Joint-Safety-Margin)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)

### Validation and Results

- [Experimental Results](Experimental-Results)
- [Testing and Validation](Testing-and-Validation)
- [MATLAB Validation](MATLAB-Validation)

### Development

- [Software Architecture](Software-Architecture)
- [Installation and Usage](Installation-and-Usage)
- [Research Notes and Limitations](Research-Notes-and-Limitations)
- [Obstacle Avoidance](Obstacle-Avoidance)
- [Development History](Development-History)

### Research

- [Publications and Citation](Publications-and-Citation)

---

## Current Development Status

| Capability | Status |
|---|---|
| Forward Kinematics | ✅ Completed |
| Workspace Analysis | ✅ Completed |
| Jacobian Modeling | ✅ Completed |
| Singularity Analysis | ✅ Completed |
| Trajectory Analysis | ✅ Completed |
| DLS Inverse Kinematics | ✅ Completed |
| Adaptive Damping | ✅ Completed |
| Singularity Avoidance | ✅ Completed |
| Joint-Limit Avoidance | ✅ Completed |
| Multi-Objective IK | ✅ Completed |
| Protected Joint Safety Margin | ✅ Completed |
| Obstacle Avoidance | 🔄 Planned |
| MATLAB Validation | 🔄 Planned |
| Experimental Hardware Validation | 🔄 Planned |

---

## Current Research Direction

The current controller combines:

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

The next planned stage is:

## Obstacle Avoidance

Obstacle avoidance will later be integrated with the existing multi-objective inverse-kinematics controller.

---

## Author

**Mohammad Yasin Alwardat**

Research areas include:

- Robotic manipulator kinematics
- Jacobian-based control
- Damped Least Squares methods
- Singularity avoidance
- Joint-limit avoidance
- Redundancy resolution
- Motion planning
- Trajectory optimization
- Obstacle avoidance
- Constraint-aware robotic control