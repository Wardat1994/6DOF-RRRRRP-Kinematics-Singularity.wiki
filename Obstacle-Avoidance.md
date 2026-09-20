# Obstacle Avoidance

## Status

```text
Planned Research Stage
```

Obstacle Avoidance has not yet been integrated into the current controller.

The present Multi-Objective IK framework already combines:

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

The next major research stage is to extend this architecture with:

```text
Obstacle Avoidance
```

The goal is to allow the manipulator to reach Cartesian targets while maintaining a safe distance from obstacles.

---

# Research Objective

The future controller should simultaneously satisfy:

```text
1. Reach the desired Cartesian target

2. Avoid translational singularities

3. Avoid joint limits

4. Respect protected joint safety bounds

5. Maintain safe clearance from obstacles
```

The planned architecture is therefore:

```text
Primary Task:
Cartesian Position Tracking

Secondary Objectives:
Singularity Avoidance
+
Joint-Limit Avoidance
+
Obstacle Avoidance

Constraint Layer:
Protected Joint Safety Bounds
+
Physical Joint Limits
```

---

# Why Obstacle Avoidance Is Important

The current controller can generate kinematically valid robot motion.

However, a kinematically valid trajectory is not automatically collision-free.

A robot can satisfy:

```text
Cartesian target accuracy
+
Joint limits
+
Singularity conditions
```

while still colliding with an obstacle.

Therefore, environmental geometry must be incorporated explicitly.

---

# Collision-Aware Motion

The future motion-planning problem can be represented as:

```text
Robot Configuration
        ↓
Forward Kinematics
        ↓
Robot Link Geometry
        ↓
Obstacle Geometry
        ↓
Minimum Distance
        ↓
Collision Risk
        ↓
Avoidance Command
```

The obstacle-avoidance term should modify the redundant robot configuration while preserving the primary Cartesian task.

---

# Obstacle Representation

The first implementation should use simple obstacle geometries.

Recommended initial obstacle types include:

```text
Sphere
```

and later:

```text
Cylinder
Box
Plane
Capsule
Mesh
```

A spherical obstacle can be represented using:

```math
O =
\left(
c_o,
r_o
\right)
```

where:

```math
c_o =
\begin{bmatrix}
x_o \\
y_o \\
z_o
\end{bmatrix}
```

is the obstacle center and:

```math
r_o
```

is its radius.

---

# Safety Distance

The controller should define a minimum safety distance:

```math
d_{\text{safe}}
```

Obstacle avoidance becomes active when the robot approaches an obstacle closer than a selected influence distance:

```math
d_{\text{influence}}
```

The desired behavior is:

```text
d > d_influence
→ obstacle avoidance inactive
```

```text
d_safe < d <= d_influence
→ avoidance gradually activates
```

```text
d <= d_safe
→ strong avoidance response
```

---

# Point-to-Obstacle Distance

For an initial simplified implementation, the Cartesian distance between a robot point:

```math
p
```

and a spherical obstacle center:

```math
c_o
```

is:

```math
d_c
=
\|p-c_o\|
```

The clearance from the spherical surface is:

```math
d
=
\|p-c_o\|-r_o
```

A collision occurs when:

```math
d
\leq
0
```

---

# End-Effector-Only Avoidance

The simplest possible implementation would consider only the end-effector position:

```math
p_e
```

and calculate:

```math
d_e
=
\|p_e-c_o\|-r_o
```

This is useful for validating the basic avoidance mathematics.

However, it is not sufficient for complete robot collision avoidance.

---

# Why End-Effector Avoidance Is Insufficient

The end-effector may safely pass around an obstacle while another robot link collides with it.

For example:

```text
End-Effector
        ✓ Safe
```

while:

```text
Link 3
        ✗ Collision
```

Therefore, the final obstacle-avoidance system should consider the complete robot structure.

---

# Link Geometry

The current forward-kinematics model provides joint positions:

```text
o0
o1
o2
o3
o4
o5
o6
```

Each robot link can initially be approximated as a line segment:

```math
L_i =
[o_i,o_{i+1}]
```

This provides a simple basis for link-to-obstacle distance calculations.

---

# Point-to-Line-Segment Distance

For a link segment defined by points:

```math
a
```

and:

```math
b
```

and an obstacle center:

```math
c
```

define:

```math
v=b-a
```

and:

```math
w=c-a
```

The projection parameter is:

```math
t
=
\frac{
w^Tv
}{
v^Tv
}
```

The parameter should be clamped:

```math
t_c
=
\operatorname{clip}(t,0,1)
```

The closest point on the link segment is:

```math
p_c
=
a+t_cv
```

The distance between the obstacle center and the link is:

```math
d_c
=
\|p_c-c\|
```

For a spherical obstacle, the surface clearance becomes:

```math
d
=
d_c-r_o
```

---

# Robot Link Radius

A more realistic collision model should assign a radius to each robot link.

If a robot link has radius:

```math
r_l
```

and the obstacle has radius:

```math
r_o
```

the clearance becomes:

```math
d
=
d_c
-
r_l
-
r_o
```

Collision occurs when:

```math
d
\leq
0
```

This creates a simple capsule-like collision approximation.

---

# Minimum Robot-Obstacle Distance

For all robot links:

```math
d_1,
d_2,
\dots,
d_n
```

the minimum clearance is:

```math
d_{\min}
=
\min_i d_i
```

This scalar can be used as the main obstacle-risk indicator.

---

# Obstacle Avoidance Cost

A future obstacle cost can activate only inside the influence region.

One possible formulation is:

```math
C_o(d)
=
\begin{cases}
0,
&
d\geq d_{\text{influence}}
\\
\frac{1}{2}
\left(
\frac{1}{d}
-
\frac{1}{d_{\text{influence}}}
\right)^2,
&
d<d_{\text{influence}}
\end{cases}
```

This is a common artificial-potential-field style formulation.

The exact formulation should be validated experimentally before being adopted as the final method.

---

# Repulsive Obstacle Direction

The obstacle-avoidance objective should move the robot in a direction that increases clearance.

Conceptually:

```math
g_o
=
-\nabla_q C_o
```

or equivalently, for a distance-based objective:

```math
g_o
=
\nabla_q d_{\min}
```

depending on the selected optimization formulation.

The goal is:

```math
d_{\min}
\uparrow
```

when an obstacle becomes active.

---

# Numerical Obstacle Gradient

The first research implementation can estimate the obstacle gradient numerically.

For generalized coordinate:

```math
q_i
```

the derivative can be approximated as:

```math
\frac{
\partial d_{\min}
}{
\partial q_i
}
\approx
\frac{
d_{\min}(q_i+\varepsilon)
-
d_{\min}(q_i-\varepsilon)
}{
2\varepsilon
}
```

The complete gradient becomes:

```math
\nabla_q d_{\min}
=
\begin{bmatrix}
\frac{\partial d_{\min}}{\partial\theta_1}
\\
\frac{\partial d_{\min}}{\partial\theta_2}
\\
\frac{\partial d_{\min}}{\partial\theta_3}
\\
\frac{\partial d_{\min}}{\partial\theta_4}
\\
\frac{\partial d_{\min}}{\partial\theta_5}
\\
\frac{\partial d_{\min}}{\partial d_6}
\end{bmatrix}
```

---

# Obstacle Activation

Obstacle avoidance should not remain active when the robot is far from obstacles.

A continuous activation function can be introduced.

For example:

```math
a_o
=
\operatorname{clip}
\left(
\frac{
d_{\text{influence}}-d
}{
d_{\text{influence}}-d_{\text{safe}}
},
0,
1
\right)
```

This produces:

```text
Far from obstacle
→ a_o = 0
```

```text
Approaching obstacle
→ 0 < a_o < 1
```

```text
At or inside safety boundary
→ a_o ≈ 1
```

---

# Obstacle Avoidance Command

The normalized obstacle gradient can be written as:

```math
\hat{g}_o
=
\frac{
g_o
}{
\|g_o\|
}
```

The obstacle secondary command may then be:

```math
u_o
=
k_o
a_o
\hat{g}_o
```

where:

```math
k_o
```

is the obstacle-avoidance gain.

---

# Integration with Current Controller

The current Multi-Objective secondary command is:

```math
u_{\text{secondary}}
=
u_s+u_l
```

where:

```text
u_s
→ Singularity Avoidance
```

and:

```text
u_l
→ Joint-Limit Avoidance
```

The planned obstacle-aware controller becomes:

```math
u_{\text{secondary}}
=
u_s
+
u_l
+
u_o
```

---

# Projected Secondary Motion

The combined command can initially be projected using the existing damped task-priority projector:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

The projected secondary motion becomes:

```math
\Delta q_{\text{secondary}}
=
N_\lambda
\left(
u_s+u_l+u_o
\right)
```

The complete generalized update becomes:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
+
N_\lambda
\left(
u_s+u_l+u_o
\right)
```

---

# Important Priority Question

Obstacle avoidance is a safety-related objective.

Therefore, treating obstacle avoidance at exactly the same priority level as manipulability optimization may not be ideal.

A more advanced architecture may assign priorities such as:

```text
Priority 1
Collision Avoidance

Priority 2
Cartesian Position Tracking

Priority 3
Joint-Limit Avoidance

Priority 4
Singularity Optimization
```

or another hierarchy depending on the research objective.

This should be studied carefully.

---

# Safety vs Tracking Trade-Off

If an obstacle blocks the direct Cartesian motion toward the target, a strict Cartesian tracking objective may conflict with collision avoidance.

Therefore, future experiments must explicitly define:

```text
When safety and tracking conflict,
which objective has priority?
```

For a physical robotic system, collision prevention normally requires strong priority.

---

# Obstacle-Aware Trajectory

The current inverse-kinematics controller primarily solves point-to-point Cartesian targets.

Obstacle avoidance may require intermediate motion.

Instead of:

```text
Start
↓
Direct target convergence
↓
Goal
```

the robot may need:

```text
Start
↓
Move around obstacle
↓
Intermediate safe configurations
↓
Goal
```

This introduces a connection between:

```text
Inverse Kinematics
```

and:

```text
Motion Planning
```

---

# Local Minima

Artificial potential-field methods can suffer from local minima.

The robot may reach a configuration where:

```text
Attractive target command
+
Repulsive obstacle command
≈ 0
```

without reaching the target.

This is a known limitation that must be evaluated experimentally.

---

# Potential Solutions to Local Minima

Possible future approaches include:

- Random perturbation
- Waypoint generation
- Global path planning
- RRT
- RRT*
- PRM
- Trajectory optimization
- Model Predictive Control
- Hierarchical optimization

The first implementation should remain simple before introducing these more advanced methods.

---

# Recommended Development Stage 1

The first obstacle experiment should use:

```text
One spherical obstacle
+
End-effector distance only
+
One Cartesian target
```

The objective is to validate:

- Distance calculation
- Activation function
- Repulsive direction
- Controller integration

---

# Recommended Development Stage 2

After the basic mathematics is validated:

```text
One spherical obstacle
+
All robot links
+
Line-segment distance
```

should be implemented.

This will test full manipulator collision awareness.

---

# Recommended Development Stage 3

The next stage can introduce:

```text
Multiple spherical obstacles
```

The minimum clearance can be calculated as:

```math
d_{\min}
=
\min_{i,j}
d_{ij}
```

where:

```text
i
→ robot link
```

and:

```text
j
→ obstacle
```

---

# Recommended Development Stage 4

After multiple-obstacle support, more realistic geometry may be introduced:

```text
Capsules
Cylinders
Boxes
Meshes
```

This would make the collision model more representative of physical environments.

---

# Proposed Source File

The planned obstacle-avoidance implementation should be placed in:

```text
src/obstacle_avoidance.py
```

Possible functions include:

```text
point_to_sphere_distance()
point_to_segment_distance()
link_to_sphere_distance()
robot_obstacle_distances()
minimum_obstacle_clearance()
obstacle_activation()
obstacle_gradient()
obstacle_avoidance_direction()
```

---

# Multi-Objective Integration

After independent validation, the obstacle term can be integrated into:

```text
src/multi_objective_ik.py
```

The controller would then combine:

```text
Adaptive DLS
+
Singularity Avoidance
+
Joint-Limit Avoidance
+
Obstacle Avoidance
+
Protected Joint Safety Bounds
```

---

# Proposed Demo File

A standalone experiment should first be created as:

```text
examples/obstacle_avoidance_demo.py
```

This should compare:

```text
Multi-Objective IK without obstacle avoidance
```

against:

```text
Multi-Objective IK with obstacle avoidance
```

---

# Proposed Test File

Automated validation should be added in:

```text
tests/test_obstacle_avoidance.py
```

---

# Required Tests

The future tests should verify:

```text
1. Correct point-to-obstacle distance

2. Correct point-to-segment distance

3. Correct link-to-obstacle distance

4. Zero avoidance outside the influence region

5. Increasing activation near an obstacle

6. Correct repulsive direction

7. Finite numerical gradient

8. Safe obstacle clearance

9. Cartesian convergence when feasible

10. Joint-limit compliance

11. Protected safety-bound compliance

12. Multi-objective integration
```

---

# Experimental Metrics

Obstacle-avoidance experiments should record:

```text
Cartesian error
Minimum obstacle clearance
sigma_min
Joint-limit margin
Joint-limit cost
Obstacle activation
Obstacle command magnitude
Secondary-task magnitude
Number of iterations
Cartesian path length
```

This will make it possible to analyze interactions between the objectives.

---

# Minimum Clearance Plot

A future result should plot:

```math
d_{\min}(k)
```

versus iteration.

A safety threshold should also be displayed:

```math
d_{\text{safe}}
```

The desired condition is:

```math
d_{\min}
\geq
d_{\text{safe}}
```

throughout the motion whenever the problem is feasible.

---

# Planned 3D Visualization

A future 3D visualization should include:

```text
Robot links
+
Start configuration
+
Goal
+
Obstacle geometry
+
End-effector trajectory
```

This will make obstacle-avoidance behavior easier to interpret.

---

# Planned Result Files

Possible future results include:

```text
results/obstacle_avoidance_path.png
results/obstacle_clearance.png
results/obstacle_activation.png
results/obstacle_error_comparison.png
results/obstacle_sigma_min.png
results/obstacle_joint_limit_margin.png
```

These files do not exist yet and should be generated only after implementation.

---

# Self-Collision

External obstacle avoidance does not automatically prevent self-collision.

Self-collision should eventually be treated as a separate constraint.

Potential checks include:

```text
Link 1 vs Link 3
Link 1 vs Link 4
Link 2 vs Link 4
Link 2 vs Link 5
...
```

Pairs of neighboring links generally require different treatment because they are physically connected.

---

# Ground Collision

The current mathematical workspace can include negative `z` values.

A future environmental model may define a ground plane such as:

```math
z=z_{\text{ground}}
```

Robot links can then be checked for minimum ground clearance.

---

# Dynamic Obstacles

The initial research stage should focus on static obstacles.

Future work may include moving obstacles:

```math
c_o(t)
```

This introduces time-dependent collision prediction.

Potential methods include:

- Velocity obstacles
- Model Predictive Control
- Dynamic trajectory optimization
- Predictive collision checking

---

# Computational Cost

Obstacle avoidance can significantly increase computational cost because:

```text
Every controller iteration
        ↓
Multiple links
        ↓
Multiple obstacles
        ↓
Distance evaluations
        ↓
Possible numerical gradient evaluations
```

Efficiency will become increasingly important as the environment complexity grows.

---

# Future Analytical Gradient

The first implementation may use finite differences for simplicity.

However, future research should investigate analytical obstacle-distance gradients.

This may improve:

- Computational efficiency
- Numerical stability
- Real-time performance

---

# Relation to Existing Research Framework

Obstacle avoidance fits naturally into the existing project progression:

```text
Forward Kinematics
        ↓
Jacobian Modeling
        ↓
Damped Least Squares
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
        ↓
Obstacle Avoidance
```

---

# Current Status Summary

Currently implemented:

```text
✅ Forward Kinematics
✅ Jacobian Modeling
✅ Singularity Analysis
✅ Damped Least Squares
✅ Adaptive Damping
✅ Singularity Avoidance
✅ Joint-Limit Avoidance
✅ Protected Joint Safety Bounds
✅ Multi-Objective IK
```

Planned:

```text
🔄 Obstacle Geometry
🔄 Collision Distance
🔄 Obstacle Activation
🔄 Obstacle Gradient
🔄 Obstacle Avoidance
🔄 Full Multi-Objective Integration
🔄 Collision-Aware Testing
```

---

# Research Goal

The long-term objective is to develop a constraint-aware controller capable of solving:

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

within one unified robotic motion-control framework.

---

# Related Wiki Pages

- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Singularity Avoidance](Singularity-Avoidance)
- [Protected Joint Safety Margin](Protected-Joint-Safety-Margin)
- [Trajectory Analysis](Trajectory-Analysis)
- [Research Notes and Limitations](Research-Notes-and-Limitations)