Welcome to the 6DOF-RRRRRP-Kinematics-Singularity wiki!
# GitHub Wiki Structure

## 1. Home

A professional landing page containing:

- Project overview
- RRRRRP robot description
- Main research objectives
- Robot image
- Current development status
- Quick links to all Wiki pages

---

## 2. Robot Architecture

Explain the robot configuration:

- 5 revolute joints
- 1 prismatic joint
- Joint numbering J1–J6
- Link dimensions
- Joint limits
- Generalized joint vector

```math
q =
[\theta_1,\theta_2,\theta_3,\theta_4,\theta_5,d_6]^T
```

---

## 3. Denavit–Hartenberg Model

Include:

- Complete DH table
- Explanation of each DH parameter
- Transformation matrix
- Individual transformations T01 through T56
- Complete transformation T06

---

## 4. Forward Kinematics

Explain:

- Forward kinematics derivation
- End-effector position
- End-effector orientation
- Intermediate joint positions
- Relationship to:

```text
src/kinematics.py
```

---

## 5. Jacobian Derivation

This should be one of the most important Wiki pages.

Include:

- Translational Jacobian Jv
- Angular Jacobian Jω
- Geometric Jacobian Jg
- Revolute-joint Jacobian columns
- Prismatic-joint Jacobian column
- Numerical finite-difference validation

The current position-control algorithms use:

```math
J_v \in \mathbb{R}^{3\times6}
```

---

## 6. Singularity Analysis

Explain:

- Jacobian rank
- Singular Value Decomposition
- Minimum singular value
- Translational singularity
- Manipulability
- Condition number

```math
J_v = U\Sigma V^T
```

As:

```math
\sigma_{\min}\rightarrow0
```

the robot approaches a translational singularity.

---

## 7. Inverse Kinematics — Damped Least Squares

Explain the DLS formulation:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

The generalized joint correction is:

```math
\Delta q
=
\alpha J_\lambda^\#e
```

Also explain why DLS improves numerical stability near singular configurations.

---

## 8. Adaptive Damping

Document:

- Fixed damping
- Adaptive damping
- Relationship between λ and σmin
- Why damping increases near singularities
- Experimental comparison plots

Conceptually:

```math
\lambda = f(\sigma_{\min})
```

---

## 9. Singularity Avoidance

Explain:

- Minimum singular-value gradient
- Numerical gradient estimation
- Secondary objective
- Null-space projection
- Experimental results

```math
\Delta q
=
\Delta q_{\text{primary}}
+
N_\lambda
\Delta q_{\text{singularity}}
```

where:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

---

## 10. Joint-Limit Avoidance

Document:

- Joint normalization
- Joint-limit margin
- Joint-limit cost
- Activation threshold
- Repulsive direction from joint boundaries
- Hard limits versus soft avoidance

Normalized joint coordinates are represented approximately as:

```math
-1
\leq
\bar{q}_i
\leq
1
```

The center of the allowable range is:

```math
\bar{q}_i=0
```

---

## 11. Multi-Objective IK Controller

This should become one of the main research pages of the Wiki.

The controller combines:

- Cartesian position tracking
- Adaptive damping
- Singularity avoidance
- Joint-limit avoidance

The generalized update is:

```math
\Delta q
=
J_\lambda^\#e
+
N_\lambda
\left(
k_sa_sg_s
+
k_la_lg_l
\right)
```

where:

- Jλ# = adaptive DLS pseudoinverse
- e = Cartesian position error
- Nλ = damped task-priority projector
- gs = singularity-avoidance direction
- gl = joint-limit-avoidance direction
- as = singularity activation level
- al = joint-limit activation level
- ks = singularity gain
- kl = joint-limit gain

---

## 12. Protected Joint Safety Margin

Explain the additional joint safety layer.

The current default safety margin is:

```math
m_{\text{safety}}=0.05
```

The controller therefore combines:

```text
Null-space joint-limit avoidance
+
Protected joint safety bounds
```

This distinction should be clearly documented.

---

## 13. Experimental Results

Create a dedicated page for numerical experiments.

Compare:

- Adaptive DLS
- Singularity Avoidance
- Joint-Limit Avoidance
- Multi-Objective IK

Current experiment:

| Method | Iterations | Final Error |
|---|---:|---:|
| Adaptive DLS | 155 | 9.666e-05 m |
| Singularity Avoidance | 33 | 9.635e-05 m |
| Joint-Limit Avoidance | 34 | 5.531e-05 m |
| Multi-Objective IK | 33 | 7.182e-05 m |

Additional Multi-Objective IK results:

```text
Final sigma_min:
1.01351868

Final joint-limit margin:
0.13176671

Final joint-limit cost:
0.05972685
```

Include:

```text
results/multi_objective_error_comparison.png
results/multi_objective_sigma_min_comparison.png
results/multi_objective_joint_limit_margin.png
results/multi_objective_path_comparison.png
```

---

## 14. Trajectory Analysis

Document:

- Joint-space interpolation
- Cartesian trajectory
- Cartesian velocity
- Manipulability along trajectory
- Minimum singular value along trajectory

---

## 15. Workspace Analysis

Explain:

- Random configuration sampling
- Joint limits
- Forward kinematics evaluation
- Reachable Cartesian workspace
- Interpretation of the 3D workspace plot

Main file:

```text
src/workspace.py
```

---

## 16. Software Architecture

Explain the purpose of each source module.

```text
src/
├── kinematics.py
├── visualization.py
├── workspace.py
├── jacobian.py
├── singularity.py
├── trajectory.py
├── inverse_kinematics.py
├── adaptive_damping.py
├── singularity_avoidance.py
├── joint_limit_avoidance.py
└── multi_objective_ik.py
```

Suggested descriptions:

```text
kinematics.py
Forward kinematics and homogeneous transformations.

visualization.py
3D visualization of the robotic manipulator.

workspace.py
Reachable workspace generation and sampling.

jacobian.py
Translational, angular, and geometric Jacobians.

singularity.py
Singular-value and manipulability analysis.

trajectory.py
Joint-space and Cartesian trajectory generation.

inverse_kinematics.py
Damped Least Squares inverse kinematics.

adaptive_damping.py
Adaptive damping based on minimum singular value.

singularity_avoidance.py
Null-space singularity avoidance.

joint_limit_avoidance.py
Joint-limit cost, margin, and avoidance.

multi_objective_ik.py
Combined multi-objective IK controller.
```

---

## 17. Testing and Validation

Document:

- Pytest
- GitHub Actions
- Finite-difference Jacobian validation
- IK convergence tests
- Adaptive damping tests
- Singularity-avoidance tests
- Joint-limit tests
- Multi-objective IK tests

Run all tests:

```bash
python -m pytest tests -v
```

GitHub Actions workflow:

```text
.github/workflows/python-tests.yml
```

---

## 18. Installation and Usage

Install dependencies:

```bash
pip install -r requirements.txt
```

Run examples:

```bash
python examples/forward_kinematics_demo.py
python examples/visualization_demo.py
python examples/workspace_demo.py
python examples/singularity_demo.py
python examples/trajectory_demo.py
python examples/trajectory_analysis_demo.py
python examples/inverse_kinematics_demo.py
python examples/adaptive_damping_demo.py
python examples/singularity_avoidance_demo.py
python examples/joint_limit_avoidance_demo.py
python examples/multi_objective_ik_demo.py
```

---

## 19. Research Notes and Limitations

The manipulator contains six joints, but the current inverse-kinematics and avoidance controllers primarily solve a three-dimensional Cartesian position task.

The controlled Cartesian variable is:

```math
p_e \in \mathbb{R}^{3}
```

The main Jacobian used for these algorithms is:

```math
J_v \in \mathbb{R}^{3\times6}
```

Therefore, the current singularity-analysis and avoidance results should primarily be interpreted as translational Cartesian singularity behavior.

The repository should not automatically assume unrestricted six-dimensional Cartesian pose controllability solely because the mechanism contains six joints.

Another important detail is that the current secondary tasks use a damped task-priority projector:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

This is not identical to an exact Moore–Penrose null-space projector when damping is nonzero.

---

## 20. Obstacle Avoidance — Planned

Planned development:

- Obstacle representation
- Point obstacles
- Spherical obstacles
- Robot-to-obstacle distance
- Minimum-distance calculation
- Safety distance
- Collision detection
- Artificial potential fields
- Repulsive obstacle gradients
- Obstacle avoidance
- Null-space obstacle avoidance
- Integration with Multi-Objective IK

Future controller concept:

```math
\text{Cartesian Tracking}
+
\text{Singularity Avoidance}
+
\text{Joint-Limit Avoidance}
+
\text{Obstacle Avoidance}
```

---

## 21. MATLAB Validation — Planned

Future MATLAB validation should include:

- Forward kinematics comparison
- Jacobian comparison
- End-effector position comparison
- Singular-value comparison
- Manipulability comparison
- MATLAB Robotics Toolbox comparison
- Numerical error tables
- Comparison plots

---

## 22. Publications and Citation

This page can later include:

- Author information
- ORCID
- Google Scholar
- ResearchGate
- Related publications
- DOI
- Zenodo archive
- Citation format

Author:

```text
Mohammad Yasin Alwardat
```

---

## 23. Development History

Suggested project-development timeline:

```text
Robot Geometry
↓
Denavit–Hartenberg Modeling
↓
Forward Kinematics
↓
3D Visualization
↓
Workspace Generation
↓
Jacobian Modeling
↓
Jacobian Validation
↓
Singularity Analysis
↓
Trajectory Analysis
↓
Damped Least Squares IK
↓
Adaptive Damping
↓
Singularity Avoidance
↓
Joint-Limit Avoidance
↓
Multi-Objective IK
↓
Protected Joint Safety Margin
↓
Obstacle Avoidance
↓
Constraint-Aware Motion Planning
↓
MATLAB Validation
↓
Experimental Hardware Validation
```

---

# Recommended Wiki Navigation

A clean Wiki navigation structure could be:

```text
Home

Robot Modeling
├── Robot Architecture
├── Denavit–Hartenberg Model
├── Forward Kinematics
├── Jacobian Derivation
└── Workspace Analysis

Analysis
├── Singularity Analysis
├── Trajectory Analysis
└── Manipulability

Inverse Kinematics
├── Damped Least Squares
├── Adaptive Damping
├── Singularity Avoidance
├── Joint-Limit Avoidance
├── Protected Joint Safety Margin
└── Multi-Objective IK Controller

Validation
├── Experimental Results
├── Testing and Validation
└── MATLAB Validation

Development
├── Software Architecture
├── Installation and Usage
├── Research Notes and Limitations
├── Obstacle Avoidance
└── Development History

Research
├── Publications and Citation
└── Author
```

---

# Recommended First Pages to Create

Start with:

```text
1. Home
2. Robot Architecture
3. Denavit–Hartenberg Model
4. Jacobian Derivation
5. Multi-Objective IK Controller
6. Experimental Results
```

These six pages will give the Wiki a strong technical and research foundation.