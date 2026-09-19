# Protected Joint Safety Margin

## Overview

The Multi-Objective IK controller includes a **Protected Joint Safety Margin** that prevents the generalized robot configuration from approaching the physical joint boundaries too closely.

This mechanism is different from the continuous Joint-Limit Avoidance objective.

The two mechanisms work together:

```text
Joint-Limit Avoidance
        ↓
Attempts to move the configuration away from joint boundaries

Protected Safety Bounds
        ↓
Prevent the configuration from entering a predefined boundary region
```

The current implementation uses a default normalized safety margin of:

```text
5%
```

---

# Motivation

A Joint-Limit Avoidance objective is a soft optimization mechanism.

It attempts to generate a motion that increases the distance from joint limits, but its effectiveness depends on:

- Secondary-task gain
- Primary Cartesian task
- Jacobian configuration
- Damped task-priority projection
- Competition with other secondary objectives

Therefore, Joint-Limit Avoidance alone does not provide a strict guarantee that the robot will remain a specified distance away from a joint boundary.

The Protected Joint Safety Margin provides an additional constraint layer.

---

# Physical Joint Limits

The robot physical limits are:

| Joint | Minimum | Maximum |
|---|---:|---:|
| J1 | -180° | +180° |
| J2 | -90° | +90° |
| J3 | -90° | +90° |
| J4 | -90° | +90° |
| J5 | -90° | +90° |
| J6 | 0.03 m | 0.48 m |

These limits define the maximum allowable physical configuration range.

---

# Generalized Joint Vector

The complete generalized configuration is:

```math
q_g =
\begin{bmatrix}
\theta_1 \\
\theta_2 \\
\theta_3 \\
\theta_4 \\
\theta_5 \\
d_6
\end{bmatrix}
```

The physical minimum and maximum vectors are:

```math
q_{\min}
```

and:

```math
q_{\max}
```

---

# Joint Center

The center of each generalized coordinate range is:

```math
q_c
=
\frac{
q_{\max}+q_{\min}
}{2}
```

The corresponding half-range is:

```math
r
=
\frac{
q_{\max}-q_{\min}
}{2}
```

This representation is useful for constructing normalized safety bounds.

---

# Normalized Joint Position

The normalized generalized coordinate is:

```math
\bar{q}_i
=
\frac{
q_i-q_{c,i}
}{
r_i
}
```

Therefore:

```text
q_bar = 0
→ center of the joint range
```

```text
q_bar = +1
→ upper physical limit
```

```text
q_bar = -1
→ lower physical limit
```

---

# Joint-Limit Margin

The normalized margin for each generalized coordinate is:

```math
m_i
=
1-
|\bar{q}_i|
```

The overall joint-limit margin is:

```math
m
=
\min_i
\left(
m_i
\right)
```

or:

```math
m
=
\min_i
\left(
1-
|\bar{q}_i|
\right)
```

Interpretation:

```text
m = 1.0
→ all generalized coordinates are at their centers

m = 0.05
→ the closest coordinate is 5% of its normalized half-range from a limit

m = 0
→ at least one coordinate reaches a physical limit
```

---

# Safety Margin Definition

The current Multi-Objective IK controller uses:

```text
safety_margin = 0.05
```

The allowed fraction of the physical half-range is therefore:

```math
f_{\text{allowed}}
=
1-s
```

where:

```math
s=0.05
```

Thus:

```math
f_{\text{allowed}}
=
0.95
```

---

# Protected Lower Bound

The protected minimum configuration is:

```math
q_{\text{safe,min}}
=
q_c
-
(1-s)r
```

For the current default:

```math
q_{\text{safe,min}}
=
q_c
-
0.95r
```

---

# Protected Upper Bound

The protected maximum configuration is:

```math
q_{\text{safe,max}}
=
q_c
+
(1-s)r
```

For the current default:

```math
q_{\text{safe,max}}
=
q_c
+
0.95r
```

---

# Protected Normalized Region

The protected region therefore satisfies:

```math
|\bar{q}_i|
\leq
0.95
```

for every generalized coordinate.

This corresponds to:

```math
m_i
\geq
0.05
```

for every joint.

---

# Physical Limits vs Protected Limits

The controller distinguishes between two regions.

## Physical Region

```math
-1
\leq
\bar{q}_i
\leq
1
```

This is the absolute physical range.

## Protected Region

```math
-0.95
\leq
\bar{q}_i
\leq
0.95
```

This is the internal region used by the Multi-Objective IK controller when:

```text
safety_margin = 0.05
```

---

# Example: Joint 2

Joint 2 has physical limits:

```text
-90° to +90°
```

Its center is:

```text
0°
```

and half-range is:

```text
90°
```

With:

```text
safety_margin = 5%
```

the allowed half-range becomes:

```math
0.95\times90^\circ
=
85.5^\circ
```

Therefore the protected limits are approximately:

```text
-85.5° to +85.5°
```

instead of:

```text
-90° to +90°
```

---

# Example: Joint 1

Joint 1 has physical limits:

```text
-180° to +180°
```

Its protected limits become:

```math
0.95\times180^\circ
=
171^\circ
```

Therefore:

```text
Protected J1 range:
-171° to +171°
```

---

# Example: Prismatic Joint

The prismatic joint has physical limits:

```text
0.03 m to 0.48 m
```

Its center is:

```math
q_c
=
\frac{
0.03+0.48
}{2}
=
0.255\text{ m}
```

Its half-range is:

```math
r
=
\frac{
0.48-0.03
}{2}
=
0.225\text{ m}
```

With a 5% safety margin:

```math
0.95r
=
0.21375\text{ m}
```

Therefore:

```math
d_{6,\text{safe,min}}
=
0.255-0.21375
=
0.04125\text{ m}
```

and:

```math
d_{6,\text{safe,max}}
=
0.255+0.21375
=
0.46875\text{ m}
```

The protected prismatic range is therefore approximately:

```text
0.04125 m to 0.46875 m
```

---

# Protected Limit Function

The protected bounds are implemented in:

```text
src/multi_objective_ik.py
```

using the function:

```python
protected_joint_limits(
    safety_margin=0.05
)
```

Conceptually:

```python
allowed_fraction = 1.0 - safety_margin

safe_min = (
    JOINT_CENTER
    - allowed_fraction * JOINT_HALF_RANGE
)

safe_max = (
    JOINT_CENTER
    + allowed_fraction * JOINT_HALF_RANGE
)
```

---

# Safety Enforcement

After the Multi-Objective controller calculates a proposed generalized update:

```math
q_g^{*}
=
q_g+\Delta q
```

the proposed state is constrained to the protected region.

Conceptually:

```python
q_safe = np.clip(
    q_proposed,
    safe_min,
    safe_max
)
```

The physical limits are also retained as the final absolute constraint.

---

# Controller Structure

The complete safety architecture can be represented as:

```text
Cartesian Position Tracking
        ↓
Adaptive DLS
        ↓
Secondary Objectives
        ↓
Singularity Avoidance
+
Joint-Limit Avoidance
        ↓
Proposed Joint Update
        ↓
Protected Safety Bounds
        ↓
Physical Joint Limits
        ↓
Final Configuration
```

---

# Soft vs Hard Mechanisms

The distinction between the mechanisms is important.

## Joint-Limit Avoidance

This is a **soft secondary objective**.

It attempts to improve the configuration before the boundary is reached.

Conceptually:

```text
Approaching joint limit
        ↓
Avoidance activation increases
        ↓
Secondary corrective motion
```

## Protected Safety Margin

This is an **explicit configuration constraint** in the current numerical implementation.

If the proposed configuration exceeds the protected region:

```text
Proposed state
        ↓
Protected clipping
        ↓
State remains inside safety bounds
```

---

# Why Both Mechanisms Are Used

Using only protected clipping could cause the robot to repeatedly remain on the protected boundary.

Using only Joint-Limit Avoidance does not strictly enforce a minimum normalized distance from the physical limit.

The combination provides:

```text
Preventive optimization
+
Explicit safety boundary
```

This is more robust than relying on either mechanism alone.

---

# Joint-Limit Activation

The Multi-Objective controller also calculates the maximum normalized joint utilization:

```math
r_q
=
\max_i
|\bar{q}_i|
```

Joint-Limit Avoidance becomes active when:

```math
r_q
>
a
```

where the current default activation threshold is:

```text
a = 0.80
```

---

# Continuous Activation

The activation level is:

```math
a_l
=
\operatorname{clip}
\left(
\frac{
r_q-a
}{
1-a
},
0,
1
\right)
```

Therefore:

```text
r_q <= 0.80
→ activation = 0
```

```text
0.80 < r_q < 1.0
→ activation increases continuously
```

```text
r_q → 1
→ activation → 1
```

---

# Adaptive Avoidance Strength

The Multi-Objective controller increases the effective Joint-Limit Avoidance gain as the joint-limit risk increases.

Conceptually:

```math
k_{l,\text{eff}}
=
k_l
a_l
\left[
1+
(M-1)a_l
\right]
```

where:

- `k_l` is the base Joint-Limit Avoidance gain
- `a_l` is the activation level
- `M` is the maximum gain multiplier

The current default maximum multiplier is:

```text
5.0
```

---

# Three Safety Layers

The current controller therefore includes three joint-boundary mechanisms:

```text
Layer 1
Joint-Limit Cost and Avoidance Direction

Layer 2
Adaptive Joint-Limit Avoidance Strength

Layer 3
Protected Joint Safety Bounds
```

The physical limits remain the absolute outer constraint.

---

# Multi-Objective Experiment

The Multi-Objective IK comparison started from a configuration with:

```text
Initial joint-limit margin:
0.06800000
```

and:

```text
Initial joint-limit cost:
0.28773800
```

The final Multi-Objective IK solution achieved:

```text
Final joint-limit margin:
0.13176671
```

with:

```text
Final joint-limit cost:
0.05972685
```

while maintaining Cartesian convergence.

---

# Multi-Objective Margin Result

The relevant comparison figure is:

![Multi-Objective Joint-Limit Margin](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/multi_objective_joint_limit_margin.png)

The protected safety threshold corresponds to:

```text
margin = 0.05
```

when:

```text
safety_margin = 5%
```

In the implemented controller, protected clipping prevents the proposed generalized configuration from moving beyond this internal safety boundary.

---

# Important Interpretation

A key distinction must be maintained when interpreting the results.

The fact that the Multi-Objective controller maintains the protected margin does not mean that the null-space Joint-Limit Avoidance objective alone guarantees this behavior.

The safety property is supported by the explicit:

```text
Protected Joint Safety Bounds
```

implemented after the generalized joint correction is calculated.

Therefore, the controller architecture should be described as:

```text
Joint-Limit Avoidance
+
Protected Joint Safety Bounds
```

rather than attributing all boundary protection to the secondary objective alone.

---

# Relationship to Cartesian Tracking

The protected bounds may modify the generalized update selected by the inverse-kinematics controller.

Therefore, Cartesian tracking must still be evaluated after safety enforcement.

The current experiments verify that the controller can maintain:

```text
Protected joint safety
+
Cartesian target convergence
```

for the tested scenarios.

---

# Relationship to Singularity Avoidance

The protected safety mechanism operates independently of the singularity objective.

The controller therefore simultaneously considers:

```text
Cartesian Error
+
Minimum Singular Value
+
Joint-Limit Risk
+
Protected Safety Bounds
```

This makes the controller suitable as a foundation for more advanced constrained redundancy-resolution research.

---

# Relationship to Future Obstacle Avoidance

Future obstacle avoidance will introduce another competing objective.

The architecture will conceptually become:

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

This separation between optimization objectives and explicit safety constraints will remain important.

---

# Adjustable Safety Margin

The safety margin is configurable.

For example:

```text
safety_margin = 0.02
```

would preserve approximately 2% of the normalized range near each physical boundary.

Similarly:

```text
safety_margin = 0.10
```

would preserve approximately 10%.

Increasing the safety margin provides more separation from the physical limits but reduces the available joint range.

---

# Design Trade-Off

The safety margin introduces a trade-off:

```text
Larger Safety Margin
        ↓
More joint-boundary protection
        ↓
Smaller usable configuration space
```

while:

```text
Smaller Safety Margin
        ↓
Larger usable configuration space
        ↓
Less separation from physical limits
```

The appropriate value depends on the robotic system and application.

---

# Current Default

The current research implementation uses:

```text
safety_margin = 0.05
```

This corresponds to maintaining an internal boundary at approximately:

```text
95% of each normalized half-range
```

from the joint center.

---

# Python Implementation

The main implementation is located in:

```text
src/multi_objective_ik.py
```

Relevant components include:

```text
JOINT_MIN
JOINT_MAX
JOINT_CENTER
JOINT_HALF_RANGE
protected_joint_limits()
multi_objective_ik_step()
solve_multi_objective_ik()
```

---

# Testing

The protected safety behavior is included in the Multi-Objective IK testing framework:

```text
tests/test_multi_objective_ik.py
```

Run:

```bash
python -m pytest tests/test_multi_objective_ik.py -v
```

For the complete test suite:

```bash
python -m pytest tests -v
```

---

# Research Significance

The Protected Joint Safety Margin separates two concepts that are often confused:

```text
Optimization
```

and:

```text
Constraint Enforcement
```

Joint-Limit Avoidance is an optimization objective.

Protected Joint Safety Bounds are an explicit constraint mechanism.

Combining them creates a more robust redundancy-resolution architecture.

---

# Current Safety Architecture

The current joint-safety strategy is:

```text
Normalize Joint Coordinates
        ↓
Evaluate Joint-Limit Risk
        ↓
Activate Joint-Limit Avoidance
        ↓
Increase Avoidance Strength Near Limits
        ↓
Project Secondary Motion
        ↓
Calculate Proposed Configuration
        ↓
Apply Protected Safety Bounds
        ↓
Apply Physical Limits
```

---

# Related Wiki Pages

- [Joint-Limit Avoidance](Joint-Limit-Avoidance)
- [Singularity Avoidance](Singularity-Avoidance)
- [Adaptive Damping](Adaptive-Damping)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Experimental Results](Experimental-Results)