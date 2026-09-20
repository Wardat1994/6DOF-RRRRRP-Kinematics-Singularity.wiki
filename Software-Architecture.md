# Software Architecture

## Overview

The project is organized as a modular Python research codebase.

The software architecture separates:

- Robot kinematics
- Visualization
- Workspace analysis
- Jacobian computation
- Singularity analysis
- Trajectory generation
- Inverse kinematics
- Adaptive damping
- Singularity avoidance
- Joint-limit avoidance
- Multi-objective inverse kinematics
- Automated testing
- Example simulations

This modular structure makes the project easier to validate, extend, and maintain.

---

# Repository Structure

The current repository is organized approximately as:

```text
6DOF-RRRRRP-Kinematics-Singularity/
│
├── .github/
│   └── workflows/
│       └── python-tests.yml
│
├── src/
│   ├── kinematics.py
│   ├── visualization.py
│   ├── workspace.py
│   ├── jacobian.py
│   ├── singularity.py
│   ├── trajectory.py
│   ├── inverse_kinematics.py
│   ├── adaptive_damping.py
│   ├── singularity_avoidance.py
│   ├── joint_limit_avoidance.py
│   └── multi_objective_ik.py
│
├── examples/
│   ├── forward_kinematics_demo.py
│   ├── visualization_demo.py
│   ├── workspace_demo.py
│   ├── singularity_demo.py
│   ├── trajectory_demo.py
│   ├── trajectory_analysis_demo.py
│   ├── inverse_kinematics_demo.py
│   ├── adaptive_damping_demo.py
│   ├── singularity_avoidance_demo.py
│   ├── joint_limit_avoidance_demo.py
│   └── multi_objective_ik_demo.py
│
├── tests/
│   ├── test_kinematics.py
│   ├── test_jacobian.py
│   ├── test_singularity.py
│   ├── test_trajectory.py
│   ├── test_inverse_kinematics.py
│   ├── test_adaptive_damping.py
│   ├── test_singularity_avoidance.py
│   ├── test_joint_limit_avoidance.py
│   └── test_multi_objective_ik.py
│
├── results/
│   └── generated figures
│
├── README.md
├── requirements.txt
└── LICENSE
```

---

# Architectural Philosophy

The codebase follows a layered research architecture.

```text
Mathematical Model
        ↓
Core Numerical Functions
        ↓
Control Algorithms
        ↓
Example Simulations
        ↓
Validation and Testing
        ↓
Generated Results
```

This structure separates reusable numerical logic from experiments and visualization.

---

# Core Kinematics Layer

The lowest software layer contains the robot geometric model.

Main file:

```text
src/kinematics.py
```

This module implements:

- DH transformation matrices
- Forward kinematics
- Joint positions
- End-effector pose extraction
- Rotation-matrix validation

This module is a dependency for almost every other component.

---

# Kinematics Dependencies

Conceptually:

```text
kinematics.py
    ↓
visualization.py
workspace.py
jacobian.py
trajectory.py
inverse_kinematics.py
```

Errors in the kinematic model would propagate through the rest of the project.

Therefore, this layer is kept simple and independently tested.

---

# Visualization Layer

Robot visualization is implemented in:

```text
src/visualization.py
```

This module uses joint positions produced by the kinematics module.

Its primary responsibility is presentation rather than robot-model computation.

Conceptually:

```text
kinematics.py
      ↓
joint positions
      ↓
visualization.py
```

---

# Workspace Module

Workspace analysis is implemented in:

```text
src/workspace.py
```

The module:

- Defines joint limits
- Samples valid configurations
- Calls forward kinematics
- Stores end-effector positions
- Produces workspace data

The dependency is:

```text
workspace.py
      ↓
kinematics.py
```

---

# Jacobian Layer

Differential kinematics is implemented in:

```text
src/jacobian.py
```

This module calculates:

- Frame origins
- Joint axes
- Translational Jacobian
- Angular Jacobian
- Geometric Jacobian
- Jacobian information

The primary dependency is:

```text
jacobian.py
      ↓
kinematics.py
```

---

# Singularity Analysis Layer

Singularity-related numerical analysis is implemented in:

```text
src/singularity.py
```

This module evaluates Jacobian-based quantities such as:

- Rank
- Singular values
- Minimum singular value
- Condition-related quantities
- Manipulability

For the current position-control framework, the translational Jacobian metrics are the most important.

---

# Trajectory Layer

Trajectory generation is implemented in:

```text
src/trajectory.py
```

The module provides:

- Joint interpolation
- Prismatic-joint interpolation
- Cartesian trajectory generation
- Trajectory-length calculation

The main dependency is:

```text
trajectory.py
      ↓
kinematics.py
```

Trajectory analysis also uses Jacobian-based quantities.

---

# Basic Inverse-Kinematics Layer

The basic iterative inverse-kinematics solver is implemented in:

```text
src/inverse_kinematics.py
```

The module uses:

```text
Forward Kinematics
+
Translational Jacobian
+
Damped Least Squares
```

The dependency structure is:

```text
inverse_kinematics.py
        ↓
kinematics.py
jacobian.py
```

---

# Adaptive Damping Layer

Adaptive damping is implemented in:

```text
src/adaptive_damping.py
```

It extends the basic DLS framework by using:

```math
\sigma_{\min}(J_v)
```

to determine the damping coefficient.

Conceptually:

```text
jacobian.py
      ↓
Singular Values
      ↓
adaptive_damping.py
```

---

# Singularity-Avoidance Layer

Singularity avoidance is implemented in:

```text
src/singularity_avoidance.py
```

This module combines:

- Adaptive DLS
- Translational minimum singular value
- Numerical sigma-min gradient
- Damped task-priority projection

Dependencies include:

```text
kinematics.py
jacobian.py
adaptive_damping.py
```

---

# Joint-Limit-Avoidance Layer

Joint-Limit Avoidance is implemented in:

```text
src/joint_limit_avoidance.py
```

The module includes:

- Joint normalization
- Joint-limit margin
- Joint-limit cost
- Avoidance direction
- Damped projected secondary motion

It also relies on Adaptive DLS for the primary Cartesian task.

---

# Multi-Objective Control Layer

The highest implemented control layer is:

```text
src/multi_objective_ik.py
```

This module integrates:

```text
Adaptive DLS
+
Activated Singularity Avoidance
+
Activated Joint-Limit Avoidance
+
Protected Joint Safety Bounds
```

The architecture is:

```text
Cartesian Tracking
        ↓
Adaptive DLS
        ↓
Secondary Objectives
        ↓
Task-Priority Projection
        ↓
Protected Safety Constraints
```

---

# Dependency Hierarchy

The current logical dependency hierarchy can be summarized as:

```text
kinematics.py
      ↓
jacobian.py
      ↓
inverse_kinematics.py
      ↓
adaptive_damping.py
      ↓
singularity_avoidance.py
      ↓
joint_limit_avoidance.py
      ↓
multi_objective_ik.py
```

Some modules reuse common lower-level modules rather than depending strictly on the immediately previous layer.

---

# Separation of Core Code and Demonstrations

Reusable numerical functions are stored in:

```text
src/
```

Executable research demonstrations are stored in:

```text
examples/
```

This separation is important.

The `src/` directory contains reusable algorithms.

The `examples/` directory contains:

- Experiment setup
- Parameter selection
- Console output
- Plot generation
- Result comparison

---

# Example Architecture

For example:

```text
src/multi_objective_ik.py
```

contains the controller implementation.

The corresponding experiment is:

```text
examples/multi_objective_ik_demo.py
```

The demo calls the reusable controller rather than placing the control algorithm directly inside the experiment script.

---

# Testing Layer

Automated tests are stored in:

```text
tests/
```

The naming structure generally mirrors the source modules.

For example:

```text
src/kinematics.py
```

is tested by:

```text
tests/test_kinematics.py
```

Similarly:

```text
src/multi_objective_ik.py
```

is tested by:

```text
tests/test_multi_objective_ik.py
```

---

# Results Layer

Generated experimental figures are stored in:

```text
results/
```

Examples include:

```text
robot_configuration.png
workspace.png
trajectory_3d.png
inverse_kinematics_error.png
singularity_avoidance_sigma_min.png
joint_limit_margin_comparison.png
multi_objective_error_comparison.png
```

This keeps generated research outputs separate from source code.

---

# Continuous Integration Layer

The automated workflow is located in:

```text
.github/workflows/python-tests.yml
```

It installs the Python environment and executes:

```bash
python -m pytest tests -v
```

This provides automatic regression testing.

---

# Main Software Flow

A typical controller execution follows:

```text
Input Robot Configuration
        ↓
Forward Kinematics
        ↓
Current Cartesian Position
        ↓
Translational Jacobian
        ↓
Controller Calculation
        ↓
Generalized Joint Update
        ↓
Constraint Enforcement
        ↓
Updated Configuration
        ↓
Repeat
```

---

# Multi-Objective Software Flow

The most advanced current solver follows:

```text
solve_multi_objective_ik()
        ↓
multi_objective_ik_step()
        ↓
get_end_effector_pose()
        ↓
translational_jacobian()
        ↓
adaptive_dls_pseudoinverse()
        ↓
sigma_min_gradient()
        ↓
joint_limit_avoidance_direction()
        ↓
secondary-task projection
        ↓
protected_joint_limits()
        ↓
updated configuration
```

---

# Data Flow

At each controller iteration, the primary data objects include:

```text
q
d6
target_position
current_position
error
Jv
sigma_min
lambda
joint-limit margin
joint-limit cost
secondary commands
updated q
updated d6
```

Histories are stored for post-processing and plotting.

---

# Function-Oriented Design

The current project primarily uses a function-oriented architecture rather than a large object-oriented robot framework.

This is appropriate for the current research stage because it provides:

- Transparent numerical operations
- Easy equation-to-code comparison
- Simple unit testing
- Low implementation overhead
- Easy experimental modification

---

# Research Transparency

A major design goal is that mathematical operations remain easy to identify in the source code.

For example:

```math
J_\lambda^\#
=
J^T
(JJ^T+\lambda^2I)^{-1}
```

has a direct corresponding implementation in the DLS functions.

Similarly:

```math
N_\lambda
=
I-J_\lambda^\#J
```

can be directly identified in the secondary-task control code.

This transparency is useful for research validation.

---

# Configuration Constants

Robot constants such as:

```text
H
a2
a3
a4
```

are defined in the kinematics model.

Joint limits are reused across control and workspace modules.

A future improvement may centralize all robot parameters into a dedicated configuration module.

For example:

```text
src/robot_config.py
```

could eventually contain:

- Link dimensions
- Joint limits
- Velocity limits
- Controller defaults
- Safety margins

---

# Current Architectural Strengths

The current structure provides:

- Clear module separation
- Reusable numerical functions
- Dedicated tests
- Dedicated demonstrations
- Stored experimental results
- Continuous integration
- Incremental research development
- Easy addition of new control objectives

---

# Current Architectural Limitations

The current codebase still has several research-stage limitations:

- Some constants exist in multiple modules
- Controller parameters are not yet centralized
- No dedicated robot model class
- No real-time control interface
- No hardware abstraction layer
- No obstacle-geometry module yet
- No dynamics module
- No logging framework
- No experiment configuration files
- No automated benchmarking suite

These are reasonable future architectural improvements.

---

# Planned Obstacle-Avoidance Architecture

The next research stage can introduce modules such as:

```text
src/obstacle_avoidance.py
```

and potentially:

```text
src/collision_geometry.py
```

The planned dependency could be:

```text
kinematics.py
      ↓
Robot Link Geometry
      ↓
Obstacle Distance
      ↓
Obstacle Gradient
      ↓
multi_objective_ik.py
```

---

# Future Multi-Objective Architecture

The controller may eventually contain:

```text
Primary Objective:
Cartesian Position Tracking

Secondary Objective 1:
Collision Avoidance

Secondary Objective 2:
Joint-Limit Avoidance

Secondary Objective 3:
Singularity Avoidance

Constraint Layer:
Protected Joint Bounds
```

More advanced versions may use hierarchical optimization instead of simply summing secondary commands.

---

# Possible Future Refactoring

A future research-quality architecture could include:

```text
src/
├── robot/
│   ├── model.py
│   ├── kinematics.py
│   └── jacobian.py
│
├── control/
│   ├── dls.py
│   ├── adaptive_damping.py
│   ├── singularity_avoidance.py
│   ├── joint_limit_avoidance.py
│   └── multi_objective.py
│
├── planning/
│   ├── trajectory.py
│   └── obstacle_avoidance.py
│
├── analysis/
│   ├── singularity.py
│   └── workspace.py
│
└── visualization/
    └── plotting.py
```

The current flatter architecture remains easier to follow during active research development.

---

# Reproducibility Architecture

The project supports reproducibility using:

```text
Source Code
+
requirements.txt
+
Automated Tests
+
Example Scripts
+
Stored Results
+
GitHub Actions
+
Wiki Documentation
```

This combination allows another researcher to inspect both the theory and the implementation.

---

# Development Principle

New functionality should follow the same architecture:

```text
1. Mathematical formulation

2. Reusable implementation in src/

3. Automated test in tests/

4. Demonstration in examples/

5. Generated figures in results/

6. Documentation in README and Wiki

7. Continuous-integration validation
```

This is the recommended structure for the planned obstacle-avoidance stage.

---

# Related Wiki Pages

- [Robot Architecture](Robot-Architecture)
- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Testing and Validation](Testing-and-Validation)
- [Installation and Usage](Installation-and-Usage)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Obstacle Avoidance](Obstacle-Avoidance)