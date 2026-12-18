# BioRobotics Simulator

Planar two-link robot kinematics and comparison of PID and fuzzy-style feedback controllers.

[![Tests](https://github.com/Devil-506/BioRobotics-Simulator/actions/workflows/tests.yml/badge.svg)](https://github.com/Devil-506/BioRobotics-Simulator/actions/workflows/tests.yml)

## How closely can a simulated joint follow a target?

The controller experiment varies the integration step and target angle. In a separate geometry check, all 81 forward and inverse kinematics round trips returned to within 5 × 10⁻¹⁶ model units of the starting point. This checks the equations, while the controller traces show overshoot and tracking error.

[Validation results](docs/validation.json) · [Experiment code](validation.py) · [Core implementation](main.py)

![PID and fuzzy controller trajectories approaching the target angle](docs/dashboard.png)

## Run the dashboard

From the repository root, use Python 3.11 or 3.12 in a virtual environment.

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dashboard.txt
python -m streamlit run dashboard.py
```

On Windows PowerShell, activate with `.\.venv\Scripts\Activate.ps1`. Open the local URL printed by Streamlit and select **Compare controllers**. The dashboard uses synthetic inputs and needs no credentials.

## How it works

```mermaid
flowchart LR
    N0["Target and parameters"]
    N1["PID or fuzzy controller"]
    N2["Numerical joint dynamics"]
    N3["Tracking and effort"]
    N0 --> N1 --> N2 --> N3
```

Two-link forward/inverse kinematics and separate scalar joint model q'' = u − 0.8 q' integrated by Euler. PID uses integral and torque clamping; fuzzy controller uses triangular memberships and nine-rule weighted average. Demonstration plots outputs/controller_comparison.png. No physical robot or medical safety validation.

## Compare your run with the published results

Open **Engineering evidence** to inspect the saved measurements. Select **Run extended validation** to calculate a fresh set under the same conditions. The table shows both runs and their signed differences. Select **Export measurements CSV** to save the comparison. Measurements may vary by machine and library version.

## Reproduce the validation

Compare two controllers across four positive/negative setpoints and two integration steps, measuring tracking RMSE, final error, effort and 2% settling time (null if not reached). Test 81 kinematic round trips. Results describe an idealized numerical model, not a physical medical robot.

```bash
python -m unittest -v
python -m unittest dashboard_checks -v
python validation.py
```

The [saved report](docs/validation.json) comes from a local run with Python 3.12.14 on x86-64 Linux. Results can vary with hardware and library versions. The screenshot shows the interactive demo, which can use different settings from the validation script.

## Damped least-squares trajectory tracking

Adds analytical two-link Jacobian, damped inverse velocity kinematics, joint-speed limiting, circular Cartesian trajectory tracking and numerical derivative/singularity tests. Run python trajectory.py to reproduce tracking metrics. This is a distinct idealized kinematics experiment, not a physical robot benchmark.

## Kinematic contract and numerical safety

Inverse kinematics supports both elbow branches (`ik(x, y, elbow='up'|'down')`). Forward-kinematics round trips verify each solution against reachable Cartesian targets. Invalid link lengths, unreachable targets, non-finite coordinates and oversized simulations are rejected. Five additional regression tests passed in [CI](https://github.com/Devil-506/BioRobotics-Simulator/actions/runs/50277553630). This is a numerical two-link model, not a validated surgical robot controller.

## Scope and development

This educational prototype was developed with AI assistance. It has no clinical validation and should never guide patient care or safety-critical decisions. See the [security notes](SECURITY.md).

To run the dashboard in Docker, build with `docker build -f Dockerfile.dashboard -t medtech-dashboard .` and start with `docker run --rm -p 127.0.0.1:8501:8501 medtech-dashboard`. Open http://127.0.0.1:8501.
