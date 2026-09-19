# Trajectory Analysis

## Overview

Trajectory analysis evaluates how the robot moves between two configurations and how the Cartesian end-effector behavior changes throughout that motion.

The current project includes:

- Joint-space interpolation
- Cartesian end-effector trajectory generation
- Cartesian position analysis
- Cartesian velocity analysis
- Translational manipulability along the trajectory
- Minimum singular value along the trajectory

The trajectory framework provides an important foundation for future:

- Motion planning
- Constraint-aware trajectory generation
- Singularity-aware planning
- Joint-limit-aware motion
- Obstacle avoidance

---

# Joint-Space Trajectory

The current trajectory generator interpolates between an initial robot configuration and a final robot configuration.

The initial configuration can be written as:

```math
q_s
=
\begin{bmatrix}
\theta_{1,s} \\
\theta_{2,s} \\
\theta_{3,s} \\
\theta_{4,s} \\
\theta_{5,s}
\end{bmatrix}
```

with initial prismatic displacement:

```math
d_{6,s}
```

The final configuration is:

```math
q_f
=
\begin{bmatrix}
\theta_{1,f} \\
\theta_{2,f} \\
\theta_{3,f} \\
\theta_{4,f} \\
\theta_{5,f}
\end{bmatrix}
```

with final prismatic displacement:

```math
d_{6,f}
```

---

# Linear Interpolation

For a normalized trajectory parameter:

```math
s \in [0,1]
```

the revolute-joint trajectory is generated using:

```math
q(s)
=
(1-s)q_s
+
sq_f
```

The prismatic joint is interpolated in the same way:

```math
d_6(s)
=
(1-s)d_{6,s}
+
sd_{6,f}
```

When:

```math
s=0
```

the robot is at the initial configuration.

When:

```math
s=1
```

the robot reaches the final configuration.

---

# Sampled Trajectory

The continuous interpolation is represented numerically by a finite number of samples.

For:

```math
N
```

trajectory points:

```math
s_k
=
\frac{k}{N-1}
```

for:

```math
k=0,1,\dots,N-1
```

Each sample produces a valid generalized configuration:

```math
q_k,
\quad
d_{6,k}
```

---

# Cartesian End-Effector Trajectory

Forward kinematics is evaluated at every sampled joint configuration.

For each sample:

```math
p_{e,k}
=
FK(q_k,d_{6,k})
```

where:

```math
p_{e,k}
=
\begin{bmatrix}
x_k \\
y_k \\
z_k
\end{bmatrix}
```

The complete Cartesian path is therefore:

```math
P =
\left\{
p_{e,0},
p_{e,1},
\dots,
p_{e,N-1}
\right\}
```

---

# Python Implementation

Trajectory generation is implemented in:

```text
src/trajectory.py
```

Important functions include:

```text
generate_joint_trajectory()
calculate_end_effector_trajectory()
generate_end_effector_trajectory()
calculate_trajectory_length()
```

---

# Joint Trajectory Generation

The function:

```python
generate_joint_trajectory(
    q_start,
    q_end,
    d6_start,
    d6_end,
    num_points
)
```

generates the complete generalized joint trajectory.

The returned data contains:

```text
q trajectory
d6 trajectory
```

for all sampled configurations.

---

# Cartesian Trajectory Generation

The generated joint trajectory is passed through forward kinematics.

Conceptually:

```text
Joint Trajectory
      ↓
Forward Kinematics
      ↓
Cartesian End-Effector Trajectory
```

For each sampled point:

```python
_, position, _ = get_end_effector_pose(
    q,
    d6
)
```

The Cartesian positions are stored for later analysis and plotting.

---

# Example Trajectory

A representative trajectory used in the project moves from:

```text
Start configuration:
[-90°, 0°, 20°, -10°, 0°]

d6 = 0.10 m
```

to:

```text
Final configuration:
[-60°, 20°, 45°, -25°, 30°]

d6 = 0.30 m
```

The example uses:

```text
200 trajectory samples
```

---

# 3D End-Effector Path

The resulting Cartesian trajectory is plotted in three dimensions.

![3D End-Effector Trajectory](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/trajectory_3d.png)

The plot shows how the end-effector moves through Cartesian space while the robot joints follow the interpolated joint-space trajectory.

---

# Running the Trajectory Demo

Run:

```bash
python examples/trajectory_demo.py
```

Main example file:

```text
examples/trajectory_demo.py
```

---

# Cartesian Position Components

The end-effector trajectory can also be represented using the individual Cartesian coordinates:

```math
x(t),
\quad
y(t),
\quad
z(t)
```

These coordinates are plotted independently to show how each Cartesian component evolves during the motion.

Example:

![Cartesian Position Components](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/trajectory_xyz_vs_time.png)

---

# Time Parameterization

For trajectory analysis, a total simulated duration can be assigned.

A representative analysis uses:

```text
Total duration = 10 s
```

If the trajectory contains:

```math
N
```

samples, the time vector can be represented as:

```math
t_k
=
\frac{kT}{N-1}
```

where:

```math
T
```

is the total trajectory duration.

---

# Cartesian Velocity

The Cartesian end-effector velocity is:

```math
v(t)
=
\frac{dp_e(t)}{dt}
```

with:

```math
v(t)
=
\begin{bmatrix}
v_x(t) \\
v_y(t) \\
v_z(t)
\end{bmatrix}
```

Because the trajectory is sampled numerically, velocity is estimated using numerical differentiation.

---

# Numerical Velocity Estimation

For discrete Cartesian samples:

```math
p_{e,k}
```

the velocity can be approximated numerically.

Conceptually:

```math
v_k
\approx
\frac{
p_{e,k+1}
-
p_{e,k-1}
}{
t_{k+1}
-
t_{k-1}
}
```

The implementation uses numerical gradient calculations to estimate the Cartesian velocity.

---

# Cartesian Speed

The scalar Cartesian speed is the magnitude of the velocity vector:

```math
\|v(t)\|
=
\sqrt{
v_x^2(t)
+
v_y^2(t)
+
v_z^2(t)
}
```

The speed indicates how quickly the end-effector moves through Cartesian space.

---

# Cartesian Speed Result

Example:

![Cartesian Speed](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/trajectory_speed.png)

This plot can reveal:

- Slow trajectory regions
- Fast trajectory regions
- Sudden changes in Cartesian speed
- Potential future velocity-limit violations

---

# Trajectory Length

The Cartesian path length can be approximated from consecutive trajectory points.

For:

```math
p_{e,0},
p_{e,1},
\dots,
p_{e,N-1}
```

the total path length is:

```math
L
=
\sum_{k=0}^{N-2}
\left\|
p_{e,k+1}
-
p_{e,k}
\right\|
```

This metric gives the physical distance traveled by the end-effector in Cartesian space.

---

# Manipulability Along the Trajectory

At every trajectory configuration, the translational Jacobian is evaluated:

```math
J_v(q_k)
```

The corresponding manipulability measure is:

```math
w(q_k)
=
\sqrt{
\det
\left(
J_vJ_v^T
\right)
}
```

This produces a manipulability history:

```math
w_0,
w_1,
\dots,
w_{N-1}
```

---

# Manipulability Result

Example:

![Trajectory Manipulability](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/trajectory_manipulability.png)

The plot makes it possible to identify regions where the robot loses Cartesian dexterity during motion.

---

# Minimum Singular Value Along the Trajectory

The translational Jacobian singular values are also evaluated at every trajectory point.

For each configuration:

```math
J_v(q_k)
=
U_k
\Sigma_k
V_k^T
```

The minimum singular value is:

```math
\sigma_{\min,k}
```

The complete history is:

```math
\sigma_{\min,0},
\sigma_{\min,1},
\dots,
\sigma_{\min,N-1}
```

---

# Minimum Singular Value Result

Example:

![Trajectory Sigma Minimum](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/trajectory_sigma_min.png)

This provides a trajectory-level singularity indicator.

---

# Why Trajectory-Level Singularity Analysis Matters

Checking only the start and end configurations is not sufficient.

A trajectory may satisfy:

```text
Safe start configuration
```

and:

```text
Safe final configuration
```

while passing through:

```text
Near-singular intermediate configuration
```

Therefore, the complete trajectory should be analyzed.

---

# Trajectory Safety Interpretation

A useful trajectory should ideally maintain:

```text
Reachability
+
Adequate sigma_min
+
Adequate manipulability
+
Joint-limit safety
+
Acceptable Cartesian velocity
```

Future work will also include:

```text
Obstacle clearance
```

---

# Relationship to the Jacobian

The trajectory itself is generated through forward kinematics, but many trajectory-quality metrics depend on the Jacobian.

At each sample:

```text
Joint Configuration
        ↓
Jacobian
        ↓
Singular Values
        ↓
Manipulability
        ↓
Trajectory Quality Metrics
```

---

# Relationship to Singularity Analysis

The minimum singular value history provides direct information about whether the trajectory approaches a translational singularity.

Conceptually:

```text
Trajectory Point
      ↓
Jv
      ↓
SVD
      ↓
sigma_min
```

A low value means the robot is moving through a poorly conditioned region.

---

# Relationship to Inverse Kinematics

The current trajectory module primarily generates motion by interpolating joint configurations directly.

A more advanced trajectory-tracking controller can instead define a desired Cartesian path:

```math
p_d(t)
```

and solve inverse kinematics repeatedly:

```math
p_d(t)
\rightarrow
IK
\rightarrow
q(t)
```

This will become important for future:

- Cartesian trajectory tracking
- Obstacle avoidance
- Constraint-aware motion planning

---

# Relationship to Multi-Objective IK

The current Multi-Objective IK controller can eventually be applied at every trajectory time step.

The future workflow can be represented as:

```text
Desired Cartesian Trajectory
            ↓
Current Target Point
            ↓
Multi-Objective IK
            ↓
Cartesian Tracking
+
Singularity Avoidance
+
Joint-Limit Avoidance
+
Obstacle Avoidance
```

This converts the current point-to-point inverse-kinematics controller into a trajectory-tracking framework.

---

# Joint Limits Along a Trajectory

Future trajectory analysis can also evaluate the normalized joint-limit margin at every trajectory sample.

For each configuration:

```math
m_k
=
m(q_k,d_{6,k})
```

A small margin indicates proximity to a joint boundary.

This would allow trajectory-level monitoring of:

```text
Joint-Limit Safety
```

in addition to singularity safety.

---

# Future Acceleration Analysis

Cartesian acceleration is:

```math
a(t)
=
\frac{dv(t)}{dt}
```

or equivalently:

```math
a(t)
=
\frac{d^2p_e(t)}{dt^2}
```

Future trajectory analysis will include:

- Cartesian acceleration
- Joint acceleration
- Acceleration constraints

---

# Future Jerk Analysis

Jerk is the derivative of acceleration:

```math
j(t)
=
\frac{da(t)}{dt}
```

Jerk analysis is useful for evaluating motion smoothness.

High jerk may indicate:

- Abrupt motion
- Poor trajectory quality
- Increased mechanical stress
- Uncomfortable or unstable motion

---

# Future Dynamic Constraints

Future trajectory planning may include:

- Maximum joint velocity
- Maximum joint acceleration
- Maximum Cartesian velocity
- Maximum Cartesian acceleration
- Maximum jerk

This will extend the current kinematic trajectory framework toward more realistic robotic motion planning.

---

# Future Obstacle-Aware Trajectories

Obstacle avoidance will require trajectory modification when robot links or the end-effector approach an obstacle.

The future planning framework may include:

```text
Desired Path
     ↓
Obstacle Distance
     ↓
Repulsive Constraint
     ↓
Modified Trajectory
```

This will be combined with the existing singularity and joint-limit objectives.

---

# Running Complete Trajectory Analysis

Run:

```bash
python examples/trajectory_analysis_demo.py
```

The script generates:

```text
results/trajectory_xyz_vs_time.png
results/trajectory_speed.png
results/trajectory_manipulability.png
results/trajectory_sigma_min.png
```

---

# Testing

Trajectory-related tests are located in:

```text
tests/test_trajectory.py
```

The tests verify:

- Trajectory dimensions
- Correct start configuration
- Correct final configuration
- Cartesian trajectory generation
- Path-length calculations
- Finite numerical results

Run:

```bash
python -m pytest tests/test_trajectory.py -v
```

---

# Main Source Files

```text
src/trajectory.py
src/kinematics.py
src/jacobian.py
src/singularity.py
examples/trajectory_demo.py
examples/trajectory_analysis_demo.py
tests/test_trajectory.py
```

---

# Research Workflow

The current trajectory-analysis workflow is:

```text
Initial Configuration
        ↓
Joint-Space Interpolation
        ↓
Forward Kinematics
        ↓
Cartesian Trajectory
        ↓
Velocity Analysis
        ↓
Jacobian Evaluation
        ↓
Manipulability
+
Minimum Singular Value
        ↓
Trajectory Quality Assessment
```

---

# Related Wiki Pages

- [Forward Kinematics](Forward-Kinematics)
- [Jacobian Derivation](Jacobian-Derivation)
- [Singularity Analysis](Singularity-Analysis)
- [Damped Least Squares](Damped-Least-Squares)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Obstacle Avoidance](Obstacle-Avoidance)