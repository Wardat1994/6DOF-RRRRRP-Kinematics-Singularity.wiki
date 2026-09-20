# Installation and Usage

## Overview

This page explains how to install, test, and run the RRRRRP robotic manipulator research project.

The repository contains:

- Kinematic modeling
- Jacobian analysis
- Workspace analysis
- Trajectory generation
- Damped Least Squares inverse kinematics
- Adaptive damping
- Singularity avoidance
- Joint-limit avoidance
- Multi-Objective IK
- Automated tests
- Numerical demonstrations

The project is implemented primarily in Python.

---

# Repository

GitHub repository:

```text
Wardat1994/6DOF-RRRRRP-Kinematics-Singularity
```

Repository URL:

```text
https://github.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity
```

---

# Requirements

The project requires Python and the dependencies defined in:

```text
requirements.txt
```

The current primary dependencies are:

```text
numpy
matplotlib
pytest
```

The GitHub Actions environment currently uses:

```text
Python 3.12
```

Using a modern Python 3 version is recommended.

---

# Clone the Repository

Open a terminal and run:

```bash
git clone https://github.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity.git
```

Then enter the project directory:

```bash
cd 6DOF-RRRRRP-Kinematics-Singularity
```

---

# Optional Virtual Environment

Using a Python virtual environment is recommended to isolate project dependencies.

Create a virtual environment:

```bash
python -m venv .venv
```

---

# Activate the Environment on Windows

In Command Prompt:

```bash
.venv\Scripts\activate
```

In PowerShell:

```powershell
.venv\Scripts\Activate.ps1
```

---

# Activate the Environment on Linux or macOS

Run:

```bash
source .venv/bin/activate
```

---

# Install Dependencies

Install the required Python packages:

```bash
python -m pip install --upgrade pip
```

Then:

```bash
pip install -r requirements.txt
```

---

# Verify the Installation

Run the complete test suite:

```bash
python -m pytest tests -v
```

If the installation and current codebase are valid, the automated tests should execute successfully.

---

# Project Structure

The main project directories are:

```text
src/
examples/
tests/
results/
.github/
```

Their roles are:

```text
src/
→ Core mathematical and control algorithms

examples/
→ Executable demonstrations and experiments

tests/
→ Automated validation

results/
→ Generated figures and numerical results

.github/
→ Continuous-integration configuration
```

---

# Forward Kinematics

The forward-kinematics implementation is located in:

```text
src/kinematics.py
```

Run the demonstration:

```bash
python examples/forward_kinematics_demo.py
```

This evaluates the robot transformation matrices and end-effector pose for a representative configuration.

---

# Robot Visualization

Run:

```bash
python examples/visualization_demo.py
```

The corresponding visualization is stored in:

```text
results/robot_configuration.png
```

Example:

![Robot Configuration](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/robot_configuration.png)

---

# Workspace Analysis

Run:

```bash
python examples/workspace_demo.py
```

This samples valid robot configurations and calculates the corresponding Cartesian end-effector positions.

The workspace result is stored in:

```text
results/workspace.png
```

Example:

![Workspace](https://raw.githubusercontent.com/Wardat1994/6DOF-RRRRRP-Kinematics-Singularity/main/results/workspace.png)

---

# Singularity Analysis

Run:

```bash
python examples/singularity_demo.py
```

This evaluates Jacobian-based singularity metrics for selected robot configurations.

The current position-control research primarily uses the translational Jacobian:

```math
J_v \in \mathbb{R}^{3\times6}
```

and metrics such as:

```math
\sigma_{\min}(J_v)
```

and:

```math
w(q)
=
\sqrt{
\det(J_vJ_v^T)
}
```

---

# Trajectory Generation

Run:

```bash
python examples/trajectory_demo.py
```

This generates a joint-space interpolation and evaluates the corresponding Cartesian end-effector trajectory.

Example output:

```text
results/trajectory_3d.png
```

---

# Complete Trajectory Analysis

Run:

```bash
python examples/trajectory_analysis_demo.py
```

This generates additional trajectory metrics such as:

```text
Cartesian position history
Cartesian speed
Manipulability
Minimum singular value
```

Generated figures include:

```text
results/trajectory_xyz_vs_time.png
results/trajectory_speed.png
results/trajectory_manipulability.png
results/trajectory_sigma_min.png
```

---

# Basic Inverse Kinematics

Run:

```bash
python examples/inverse_kinematics_demo.py
```

The basic inverse-kinematics solver uses Damped Least Squares:

```math
J_\lambda^\#
=
J_v^T
\left(
J_vJ_v^T+\lambda^2I
\right)^{-1}
```

Generated figures include:

```text
results/inverse_kinematics_path.png
results/inverse_kinematics_error.png
```

---

# Adaptive Damping

Run:

```bash
python examples/adaptive_damping_demo.py
```

This compares fixed damping with adaptive damping.

The adaptive method changes:

```math
\lambda
```

according to:

```math
\sigma_{\min}(J_v)
```

Generated results include:

```text
results/dls_error_comparison.png
results/dls_damping_comparison.png
results/dls_sigma_min_comparison.png
results/dls_path_comparison.png
```

---

# Singularity Avoidance

Run:

```bash
python examples/singularity_avoidance_demo.py
```

The Singularity Avoidance controller combines:

```text
Adaptive DLS
+
sigma_min gradient
+
Damped task-priority projection
```

Generated results include:

```text
results/singularity_avoidance_sigma_min.png
results/singularity_avoidance_error.png
results/singularity_avoidance_activity.png
results/singularity_avoidance_path.png
```

---

# Joint-Limit Avoidance

Run:

```bash
python examples/joint_limit_avoidance_demo.py
```

The controller uses:

```text
Normalized joint coordinates
+
Joint-limit margin
+
Joint-limit cost
+
Projected avoidance motion
```

Generated results include:

```text
results/joint_limit_margin_comparison.png
results/joint_limit_cost_comparison.png
results/joint_limit_error_comparison.png
results/joint_limit_path_comparison.png
```

---

# Multi-Objective IK

Run:

```bash
python examples/multi_objective_ik_demo.py
```

This is the most advanced implemented controller.

It combines:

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

Generated results include:

```text
results/multi_objective_error_comparison.png
results/multi_objective_sigma_min_comparison.png
results/multi_objective_joint_limit_margin.png
results/multi_objective_path_comparison.png
```

---

# Recommended Execution Order

For a first-time user, the recommended order is:

```text
1. Forward Kinematics

2. Robot Visualization

3. Workspace Analysis

4. Singularity Analysis

5. Trajectory Generation

6. Trajectory Analysis

7. Basic Inverse Kinematics

8. Adaptive Damping

9. Singularity Avoidance

10. Joint-Limit Avoidance

11. Multi-Objective IK
```

This follows the logical development of the project.

---

# Running Individual Tests

Kinematics:

```bash
python -m pytest tests/test_kinematics.py -v
```

Jacobian:

```bash
python -m pytest tests/test_jacobian.py -v
```

Singularity analysis:

```bash
python -m pytest tests/test_singularity.py -v
```

Trajectory:

```bash
python -m pytest tests/test_trajectory.py -v
```

Inverse kinematics:

```bash
python -m pytest tests/test_inverse_kinematics.py -v
```

Adaptive damping:

```bash
python -m pytest tests/test_adaptive_damping.py -v
```

Singularity avoidance:

```bash
python -m pytest tests/test_singularity_avoidance.py -v
```

Joint-Limit Avoidance:

```bash
python -m pytest tests/test_joint_limit_avoidance.py -v
```

Multi-Objective IK:

```bash
python -m pytest tests/test_multi_objective_ik.py -v
```

---

# Run All Tests

The recommended validation command is:

```bash
python -m pytest tests -v
```

This should normally be executed after modifying any core numerical or control module.

---

# GitHub Codespaces

The repository can also be executed using GitHub Codespaces.

After opening the repository in Codespaces, the terminal should be located inside the project directory.

Install dependencies if necessary:

```bash
pip install -r requirements.txt
```

Then run:

```bash
python -m pytest tests -v
```

or any demonstration script.

For example:

```bash
python examples/multi_objective_ik_demo.py
```

---

# Synchronizing Codespaces

If files were modified through the GitHub website while a Codespace was already open, update the local Codespace before running the new version.

Use:

```bash
git pull --rebase origin main
```

This synchronizes the Codespace with the current `main` branch.

---

# Check Repository Status

Use:

```bash
git status
```

This shows whether local files have been modified or whether generated results have not yet been committed.

---

# Save Generated Results

After running an experiment, new or modified result figures can be staged using:

```bash
git add results/
```

Then commit:

```bash
git commit -m "Update experimental results"
```

and push:

```bash
git push
```

For research work, more specific commit messages are recommended whenever possible.

For example:

```bash
git commit -m "Add multi-objective IK comparison results"
```

---

# Update the Local Repository

Before beginning new work, it is good practice to synchronize with the remote branch:

```bash
git pull --rebase origin main
```

This is especially important when repository files were edited using both:

```text
GitHub Web Interface
```

and:

```text
GitHub Codespaces
```

---

# Python Imports

Example scripts import reusable functions from:

```text
src/
```

Therefore, the scripts should normally be executed from the repository root.

Correct:

```bash
python examples/multi_objective_ik_demo.py
```

Avoid changing into the `examples/` directory unless the import configuration is adjusted.

---

# Generated Figures

Most experimental scripts save figures to:

```text
results/
```

The generated images are used in:

- README documentation
- GitHub Wiki pages
- Research result comparisons
- Future publications and presentations

---

# Modifying Controller Parameters

The research demos contain parameters such as:

```text
damping
step size
tolerance
maximum iterations
sigma threshold
singularity gain
joint-limit gain
safety margin
```

These can be modified to study controller behavior.

However, parameter changes should be documented when comparing experimental results.

---

# Reproducible Experiments

For reproducible experiments, record:

```text
Initial robot configuration
Target position
Controller parameters
Number of iterations
Convergence tolerance
Joint-limit parameters
Singularity thresholds
Generated result files
Software version or Git commit
```

This makes later numerical comparisons more reliable.

---

# Research Workflow

A recommended development workflow is:

```text
Modify or add algorithm
        ↓
Run relevant unit test
        ↓
Run complete test suite
        ↓
Run demonstration
        ↓
Inspect numerical output
        ↓
Inspect generated plots
        ↓
Commit source changes
        ↓
Commit validated results
        ↓
Confirm GitHub Actions
```

---

# Current Implemented Capabilities

The project currently supports:

```text
Forward Kinematics
3D Robot Visualization
Workspace Sampling
Jacobian Modeling
Numerical Jacobian Validation
Translational Singularity Analysis
Trajectory Analysis
Damped Least Squares IK
Adaptive Damping
Singularity Avoidance
Joint-Limit Avoidance
Protected Joint Safety Bounds
Multi-Objective IK
Automated Testing
Continuous Integration
```

---

# Planned Capability

The next major research stage is:

```text
Obstacle Avoidance
```

This will later extend the Multi-Objective IK architecture with obstacle-distance and collision-avoidance objectives.

---

# Troubleshooting

If Python cannot find a required package, run:

```bash
pip install -r requirements.txt
```

If the local repository does not contain a recently committed GitHub file, run:

```bash
git pull --rebase origin main
```

If tests fail after a code modification, run the affected test module first.

For example:

```bash
python -m pytest tests/test_multi_objective_ik.py -v
```

Then run the complete suite after resolving the issue.

---

# Related Wiki Pages

- [Software Architecture](Software-Architecture)
- [Testing and Validation](Testing-and-Validation)
- [Forward Kinematics](Forward-Kinematics)
- [Trajectory Analysis](Trajectory-Analysis)
- [Damped Least Squares](Damped-Least-Squares)
- [Multi-Objective IK Controller](Multi-Objective-IK-Controller)
- [Experimental Results](Experimental-Results)