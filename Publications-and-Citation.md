# Publications and Citation

## Overview

This page describes how the RRRRRP robotic manipulator project should be referenced in academic work, research reports, theses, presentations, and future publications.

The repository currently serves as a research software implementation covering:

- Robot kinematic modeling
- Forward kinematics
- Jacobian analysis
- Translational singularity analysis
- Workspace analysis
- Trajectory analysis
- Damped Least Squares inverse kinematics
- Adaptive damping
- Singularity avoidance
- Joint-limit avoidance
- Protected joint safety bounds
- Multi-Objective inverse kinematics

The repository is intended to support ongoing robotics research and future scientific publications.

---

# Project Title

The recommended project title is:

```text
6-Joint RRRRRP Robotic Manipulator:
Kinematics, Singularity Analysis, and Multi-Objective Inverse Kinematics
```

A shorter citation title may be used as:

```text
6DOF-RRRRRP-Kinematics-Singularity
```

---

# Author

```text
Mohammad Yasin Alwardat
```

Research areas associated with this project include:

- Robotic manipulator kinematics
- Jacobian-based control
- Singularity analysis
- Damped Least Squares
- Adaptive damping
- Singularity avoidance
- Joint-limit avoidance
- Redundancy resolution
- Multi-objective inverse kinematics
- Constraint-aware robotic control
- Motion planning
- Obstacle avoidance

---

# Repository

The project source code is publicly available at:

```text
https://github.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity
```

Repository owner:

```text
Wardat1994
```

Repository name:

```text
6DOF-RRRRRP-Kinematics-Singularity
```

---

# Recommended Software Citation

Until a formal archival DOI is created, the project may be referenced as:

```text
Alwardat, M. Y. (2026).
6-Joint RRRRRP Robotic Manipulator: Kinematics, Singularity Analysis,
and Multi-Objective Inverse Kinematics.
GitHub repository.
https://github.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity
```

If a specific version or commit was used in an experiment, the corresponding version information should also be reported.

---

# BibTeX Citation

A preliminary BibTeX citation can be written as:

```bibtex
@software{alwardat_rrrrrp_2026,
  author  = {Mohammad Yasin Alwardat},
  title   = {6-Joint RRRRRP Robotic Manipulator: Kinematics, Singularity Analysis, and Multi-Objective Inverse Kinematics},
  year    = {2026},
  url     = {https://github.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity},
  note    = {GitHub repository}
}
```

This entry can later be updated if the repository receives:

```text
DOI
Version number
Release identifier
Publication reference
```

---

# Citing a Specific Version

For reproducible scientific work, citing only the repository homepage may not be sufficient.

A stronger citation should identify the exact software version used.

Recommended information includes:

```text
Repository
Git branch
Git commit hash
Release tag
Date accessed
Python version
Important controller parameters
```

For example:

```text
Repository:
Wardat1994/6DOF-RRRRRP-Kinematics-Singularity

Branch:
main

Commit:
<commit-hash>

Python:
3.12

Accessed:
<date>
```

---

# Why Commit-Level Citation Matters

The project is under active development.

Future changes may modify:

- Controller gains
- Algorithm implementations
- Joint-limit handling
- Singularity metrics
- Obstacle-avoidance behavior
- Experimental scenarios

Therefore:

```text
Same repository
```

does not always mean:

```text
Same numerical implementation
```

Recording the Git commit improves reproducibility.

---

# Scientific Reproducibility

A research publication using this repository should ideally report:

```text
Robot geometry
DH parameters
Joint limits
Initial configuration
Target configuration
Controller parameters
Convergence tolerance
Maximum iterations
Safety margin
Software version
Git commit
```

This allows other researchers to reproduce the numerical experiment.

---

# Recommended Method Description

The current controller can be described generally as:

```text
A redundant Cartesian position inverse-kinematics framework based on
Adaptive Damped Least Squares with activated singularity avoidance,
joint-limit avoidance, and protected joint safety bounds.
```

The primary task uses:

```math
J_v \in \mathbb{R}^{3\times6}
```

to solve three-dimensional Cartesian position tracking.

---

# Core Controller Equation

The current Multi-Objective IK structure can be represented as:

```math
\Delta q
=
\alpha
J_\lambda^\#
e
+
N_\lambda
\left(
u_s+u_l
\right)
```

where:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

and:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

The controller combines:

```text
Primary Cartesian Tracking
+
Singularity Avoidance
+
Joint-Limit Avoidance
```

with explicit protected joint safety bounds.

---

# Terminology for Publications

For scientific precision, the following terminology is recommended.

Use:

```text
Translational Jacobian
```

for:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

Use:

```text
Translational singularity
```

when:

```math
\operatorname{rank}(J_v)<3
```

Use:

```text
Minimum translational singular value
```

for:

```math
\sigma_{\min}(J_v)
```

Use:

```text
Translational manipulability
```

for:

```math
w(q)
=
\sqrt{
\det(J_vJ_v^T)
}
```

---

# Important Modeling Statement

The robot has six generalized joint coordinates, but the current controller primarily solves a three-dimensional Cartesian position task.

Therefore, future publications should avoid stating that:

```text
Six joints automatically provide unrestricted 6D Cartesian pose control.
```

Instead, the validated current scope should be described as:

```text
Redundant Cartesian position control
```

using:

```math
J_v
\in
\mathbb{R}^{3\times6}
```

A separate structural mobility analysis is required before making stronger full-pose claims.

---

# Damped Projection Terminology

The current controller uses:

```math
N_\lambda
=
I-J_\lambda^\#J_v
```

Because:

```math
J_\lambda^\#
```

is a damped pseudoinverse, this operator is more accurately described as a:

```text
Damped Task-Priority Projector
```

rather than an exact Moore-Penrose null-space projector.

This terminology should be maintained in publications and presentations.

---

# Reporting Experimental Results

Experimental results should always identify the tested scenario.

Recommended wording:

```text
"For the evaluated numerical scenario, the proposed controller converged
to the Cartesian target while improving the singularity and joint-limit
metrics."
```

Avoid unsupported universal statements such as:

```text
"The controller is always superior."
```

or:

```text
"The method guarantees global convergence."
```

---

# Current Representative Experiment

The current Multi-Objective IK experiment started from:

```text
q_initial =
[-40.185°, 60.300°, 53.672°, 33.222°, 78.732°]

d6_initial =
0.4647 m
```

with:

```text
Initial sigma_min =
1.93697243e-05

Initial joint-limit margin =
0.06800000

Initial joint-limit cost =
0.28773800
```

---

# Current Multi-Objective Result

For that numerical experiment:

```text
Converged:
True

Iterations:
33

Final Cartesian error:
7.18180001e-05 m

Final sigma_min:
1.01351868

Final joint-limit margin:
0.13176671

Final joint-limit cost:
0.05972685
```

These values should always be presented as results from the specific tested experiment.

---

# Comparison Result

For the same experimental scenario:

| Method | Iterations | Final Cartesian Error | Final sigma_min | Final Joint-Limit Margin |
|---|---:|---:|---:|---:|
| Adaptive DLS | 155 | 9.66617368e-05 m | 0.979932361 | ≈ 0 |
| Singularity Avoidance | 33 | 9.63488618e-05 m | 0.994639769 | 0.03103274 |
| Joint-Limit Avoidance | 34 | 5.53069285e-05 m | 0.993653858 | 0.03719164 |
| Multi-Objective IK | 33 | 7.18180001e-05 m | 1.01351868 | 0.13176671 |

These values should not be generalized beyond the evaluated conditions without additional experiments.

---

# Publication-Quality Benchmarking

Before using controller-performance results in a scientific publication, a larger benchmark should be performed.

The benchmark should include:

```text
Multiple initial configurations
Multiple Cartesian targets
Near-singular configurations
Joint-limit configurations
Nominal configurations
Randomized valid configurations
```

Metrics should include:

```text
Success rate
Iteration count
Cartesian error
Minimum sigma_min
Joint-limit margin
Joint-limit cost
Path length
Computation time
```

---

# Statistical Reporting

For a larger benchmark, report statistics such as:

```text
Mean
Median
Standard deviation
Minimum
Maximum
Success percentage
```

This would provide stronger scientific evidence than one representative experiment.

---

# Figures for Publications

The repository already contains several figures that may be useful for scientific presentations and future papers.

Examples include:

```text
results/robot_configuration.png
results/workspace.png
results/trajectory_3d.png
results/trajectory_manipulability.png
results/trajectory_sigma_min.png

results/dls_error_comparison.png
results/dls_damping_comparison.png

results/singularity_avoidance_sigma_min.png
results/singularity_avoidance_error.png

results/joint_limit_margin_comparison.png
results/joint_limit_cost_comparison.png

results/multi_objective_error_comparison.png
results/multi_objective_sigma_min_comparison.png
results/multi_objective_joint_limit_margin.png
results/multi_objective_path_comparison.png
```

The original numerical data should also be retained whenever possible for publication-quality plots.

---

# Recommended Future Data Export

Future experiments should save numerical histories in a machine-readable format such as:

```text
CSV
NPZ
JSON
MAT
```

rather than storing only figures.

This allows plots to be regenerated without rerunning the entire experiment.

---

# Possible Publication Topics

The current research architecture could support future work in areas such as:

```text
Adaptive Damped Least Squares for Redundant Manipulators
```

```text
Singularity Avoidance Using Minimum Singular Value Optimization
```

```text
Joint-Limit-Aware Redundancy Resolution
```

```text
Multi-Objective Inverse Kinematics
```

```text
Constraint-Aware Motion Control for RRRRRP Manipulators
```

```text
Integrated Singularity, Joint-Limit, and Obstacle Avoidance
```

The exact publication claims should depend on the final validated research results.

---

# Obstacle-Avoidance Publication Stage

Obstacle avoidance is still planned.

Therefore, current publications or repository descriptions should not claim that obstacle avoidance is already implemented.

Current status:

```text
Obstacle Avoidance:
Planned
```

After implementation and validation, the controller may be extended to:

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

---

# MATLAB Validation Before Publication

Independent MATLAB validation is also planned.

Before a final journal or thesis result is presented, it would be valuable to compare:

```text
Python Forward Kinematics
vs
MATLAB Forward Kinematics
```

and:

```text
Python Jacobian
vs
MATLAB Jacobian
```

as an additional verification layer.

---

# DOI Archiving

A future stable version of the repository can be archived through a research software repository such as Zenodo.

This can provide a permanent DOI for a specific software release.

After a DOI is created, the citation on this page should be updated.

Do not add a DOI until an actual DOI has been issued.

---

# CITATION.cff

A future improvement is to create:

```text
CITATION.cff
```

in the repository root.

This allows GitHub to display a:

```text
Cite this repository
```

option.

A future `CITATION.cff` may contain:

```yaml
cff-version: 1.2.0
message: "If you use this software, please cite it using the metadata below."
title: "6-Joint RRRRRP Robotic Manipulator: Kinematics, Singularity Analysis, and Multi-Objective Inverse Kinematics"
type: software
authors:
  - family-names: Alwardat
    given-names: Mohammad Yasin
repository-code: "https://github.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity"
```

The citation metadata can later be extended with:

```text
Version
Release date
DOI
ORCID
Publication reference
```

when appropriate.

---

# Academic Integrity

When using external algorithms, textbooks, papers, or software frameworks in future research, those sources should be cited independently.

The repository citation identifies this software project.

It does not replace citations for:

- Denavit-Hartenberg theory
- Jacobian theory
- Damped Least Squares methods
- Singularity-analysis methods
- Robotics Toolbox
- External algorithms
- Research literature

---

# Current Citation Status

Currently available:

```text
✅ Public GitHub repository
✅ Author identification
✅ Software citation format
✅ BibTeX template
✅ Reproducibility guidance
```

Future:

```text
🔄 CITATION.cff
🔄 Versioned software release
🔄 Zenodo archive
🔄 DOI
🔄 Associated journal publication
```

---

# Related Wiki Pages

- [Home](Home)
- [Experimental Results](Experimental-Results)
- [Testing and Validation](Testing-and-Validation)
- [Research Notes and Limitations](Research-Notes-and-Limitations)
- [MATLAB Validation](MATLAB-Validation)
- [Development History](Development-History)