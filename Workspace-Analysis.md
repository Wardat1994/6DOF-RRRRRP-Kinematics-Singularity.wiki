# Workspace Analysis

## Overview

The reachable workspace represents the set of Cartesian positions that the robot end-effector can reach while respecting the implemented joint limits.

For the RRRRRP manipulator, the workspace is estimated numerically by sampling valid robot configurations and evaluating the corresponding end-effector positions through forward kinematics.

The general workflow is:

```text
Joint-Limit Definition
        ↓
Random Joint Sampling
        ↓
Forward Kinematics
        ↓
End-Effector Position
        ↓
Workspace Point Cloud
```

---

# Joint Limits Used

The current workspace generator uses the following revolute-joint limits:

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

For joints J2–J5:

```math
-\frac{\pi}{2}
\leq
\theta_i
\leq
\frac{\pi}{2}
```

and:

```math
0.03
\leq
d_6
\leq
0.48
```

---

# Numerical Workspace Estimation

The workspace is estimated using random configuration sampling.

For each sample:

```text
1. Generate valid joint values
2. Evaluate forward kinematics
3. Extract the Cartesian end-effector position
4. Store the resulting point
```

For a sampled configuration:

```math
q_k =
\begin{bmatrix}
\theta_{1,k} \\
\theta_{2,k} \\
\theta_{3,k} \\
\theta_{4,k} \\
\theta_{5,k}
\end{bmatrix}
```

with corresponding prismatic displacement:

```math
d_{6,k}
```

forward kinematics gives:

```math
p_{e,k}
=
\begin{bmatrix}
x_k \\
y_k \\
z_k
\end{bmatrix}
```

Repeating this process produces a Cartesian point cloud:

```math
\mathcal{W}
=
\left\{
p_{e,1},
p_{e,2},
\dots,
p_{e,N}
\right\}
```

where:

```math
N
```

is the number of sampled robot configurations.

---

# Python Implementation

Workspace generation is implemented in:

```text
src/workspace.py
```

The module uses:

```text
src/kinematics.py
```

to evaluate the end-effector position for each sampled configuration.

---

# Sampling Method

Each generalized coordinate is sampled within its allowable range.

Conceptually:

```python
q = random_sample_between(
    Q_MIN,
    Q_MAX
)

d6 = random_sample_between(
    D6_MIN,
    D6_MAX
)
```

The end-effector position is then obtained using:

```python
_, position, _ = get_end_effector_pose(
    q,
    d6
)
```

The Cartesian position is stored as one workspace point.

---

# Workspace Point Cloud

The workspace can be represented as a matrix:

```math
P =
\begin{bmatrix}
x_1 & y_1 & z_1 \\
x_2 & y_2 & z_2 \\
\vdots & \vdots & \vdots \\
x_N & y_N & z_N
\end{bmatrix}
```

with:

```math
P
\in
\mathbb{R}^{N\times3}
```

Each row represents one reachable end-effector position.

---

# 3D Workspace Visualization

The workspace is visualized as a three-dimensional Cartesian point cloud.

![Reachable Workspace](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/workspace.png)

The axes represent:

```text
X [m]
Y [m]
Z [m]
```

The density and distribution of the points provide a numerical approximation of the robot's reachable Cartesian region.

---

# Running the Workspace Demo

Run:

```bash
python examples/workspace_demo.py
```

The script generates the sampled workspace and produces the corresponding 3D visualization.

Main example file:

```text
examples/workspace_demo.py
```

---

# Reproducible Sampling

A fixed random seed can be used during workspace generation.

This is important because it allows:

- Reproducible experiments
- Consistent plots
- Comparison between algorithm versions
- Easier debugging
- Repeatable research results

With a fixed seed, the same random joint configurations can be generated again.

---

# Interpretation of the Workspace

The generated point cloud provides information about:

- Maximum reach
- Minimum reach
- Cartesian coverage
- Workspace asymmetry
- Regions with low point density
- Potential trajectory limitations

The workspace is influenced by:

```text
Link lengths
+
Joint limits
+
Joint arrangement
+
Prismatic displacement range
```

---

# Maximum Reach

The distance from the robot base to a workspace point can be calculated as:

```math
r
=
\sqrt{
x^2+y^2+z^2
}
```

The maximum sampled reach is:

```math
r_{\max}
=
\max_k
\left(
\|p_{e,k}\|
\right)
```

Similarly, the minimum sampled reach is:

```math
r_{\min}
=
\min_k
\left(
\|p_{e,k}\|
\right)
```

These values provide useful numerical indicators of the manipulator's radial operating range.

---

# Cartesian Bounds

The sampled workspace can also be summarized using coordinate bounds.

For example:

```math
x_{\min}
=
\min_k x_k
```

```math
x_{\max}
=
\max_k x_k
```

Similarly:

```math
y_{\min},
\quad
y_{\max}
```

and:

```math
z_{\min},
\quad
z_{\max}
```

These values define a Cartesian bounding region around the sampled workspace.

---

# Important Interpretation Note

The sampled workspace is a **numerical approximation**.

It is not an exact analytical boundary of the robot's reachable workspace.

The approximation depends on:

- Number of samples
- Sampling distribution
- Joint-limit implementation
- Random seed

Increasing the number of samples generally improves the visible workspace coverage.

---

# Sampling Density

A low number of samples can leave large gaps in the workspace visualization.

A larger number of samples gives a denser approximation.

Conceptually:

```text
Few Samples
    ↓
Sparse Workspace Approximation

Many Samples
    ↓
Dense Workspace Approximation
```

However, increasing the number of samples also increases computation time.

---

# Relationship to Forward Kinematics

Workspace analysis depends directly on forward kinematics.

The dependency is:

```text
Joint Configuration
        ↓
Forward Kinematics
        ↓
End-Effector Position
        ↓
Workspace Point
```

Therefore, workspace accuracy depends on the correctness of the forward-kinematics model.

---

# Relationship to Trajectory Planning

A desired Cartesian trajectory should remain inside the reachable workspace.

A trajectory point outside the workspace may be unreachable.

Therefore:

```text
Workspace Analysis
        ↓
Reachability Assessment
        ↓
Trajectory Feasibility
```

Workspace information can later support:

- Trajectory planning
- Target validation
- Motion constraints
- Obstacle-aware planning

---

# Relationship to Singularity Analysis

A position may be reachable while still corresponding to a poor or singular robot configuration.

Therefore:

```text
Reachable
```

does not necessarily mean:

```text
Well Conditioned
```

The workspace and singularity analysis should be considered together.

A complete motion-planning framework should consider:

```text
Reachability
+
Singularity Avoidance
+
Joint Limits
+
Obstacle Constraints
```

---

# Relationship to Joint Limits

The workspace is directly constrained by the allowed ranges of the generalized coordinates.

Changing:

```text
Q_MIN
Q_MAX
D6_MIN
D6_MAX
```

changes the reachable Cartesian region.

This makes joint-limit definitions an important part of workspace analysis.

---

# Relationship to Obstacle Avoidance

Workspace analysis provides the geometric foundation for future obstacle-avoidance research.

A future obstacle planner must determine whether a collision-free path exists inside the robot's reachable region.

The future planning problem will involve:

```text
Reachable Workspace
+
Robot Geometry
+
Obstacle Geometry
+
Safety Distance
+
Joint Constraints
```

---

# Future Workspace Extensions

Possible future improvements include:

- Analytical workspace boundary estimation
- Workspace voxelization
- Reachability maps
- Manipulability maps
- Singularity-aware workspace maps
- Joint-limit-aware workspace maps
- Collision-free workspace maps
- Task-space feasibility maps
- Orientation-constrained workspace analysis

---

# Workspace Quality Metrics

Future analysis can assign additional information to each workspace point.

For example:

```math
p_e
\rightarrow
\sigma_{\min}
```

or:

```math
p_e
\rightarrow
w(q)
```

where:

- `σmin` measures singularity proximity
- `w(q)` measures translational manipulability

This would transform a simple point cloud into a quality-aware workspace map.

---

# Workspace and Redundancy

Because the current Cartesian task has dimension three while the robot contains six generalized joint variables, multiple robot configurations may reach similar Cartesian positions.

Therefore:

```text
One Cartesian Position
        ↓
Multiple Joint Configurations
```

These redundant configurations can have different:

- Singularity metrics
- Joint-limit margins
- Manipulability values
- Future obstacle-clearance values

This redundancy is later exploited by the multi-objective controller.

---

# Main Source Files

```text
src/workspace.py
src/kinematics.py
examples/workspace_demo.py
```

---

# Related Wiki Pages

- [Robot Architecture](Robot-Architecture)
- [Denavit–Hartenberg Model](Denavit-Hartenberg-Model)
- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Singularity Analysis](Singularity-Analysis)
- [Trajectory Analysis](Trajectory-Analysis)