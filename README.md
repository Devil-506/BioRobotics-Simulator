# BioRobotics Simulator

Planar two-link robot kinematics and comparison of PID and fuzzy-style feedback controllers.

**Status:** Educational engineering prototype using synthetic data only. AI-assisted implementation; review before claiming independent authorship. Not clinically validated or suitable for patient care or safety-critical deployment.

## Quick start

```bash
python -m venv .venv
# Activate the environment, then:
python -m pip install -r requirements.txt
python main.py
python -m unittest -v
```

## Architecture and methods

Two-link forward/inverse kinematics and separate scalar joint model q'' = u − 0.8 q' integrated by Euler. PID uses integral and torque clamping; fuzzy controller uses triangular memberships and nine-rule weighted average. Demonstration plots outputs/controller_comparison.png. No physical robot or medical safety validation.

## Validation

Automated checks in test_main.py; CI uses Python 3.11. Synthetic experiments are not evidence of clinical performance.

## Next steps

Validate on appropriately licensed real-world data or hardware, document failure modes and verify security and performance. Never commit patient data or secrets.


## Interactive dashboard — Robotics and control studio

Compare PID and fuzzy-rule responses, measure tracking error and torque, and solve two-link inverse kinematics in a separate interactive view.

```bash
python -m pip install -r requirements-dashboard.txt
python -m streamlit run dashboard.py
```

Open the local URL printed by Streamlit (normally http://127.0.0.1:8501). Light/dark themes are available in Streamlit settings. No credentials or patient data are required. The dashboard uses the same computational functions as the CLI or a documented extension of them.

Run dashboard checks with `python -m unittest dashboard_checks -v`. CI runs both core and dashboard tests. No hosted deployment or clinical validation is claimed.

[![Tests](https://github.com/Devil-506/BioRobotics-Simulator/actions/workflows/tests.yml/badge.svg)](https://github.com/Devil-506/BioRobotics-Simulator/actions/workflows/tests.yml)


## V3 — Reproducible engineering evidence

Compare two controllers across four positive/negative setpoints and two integration steps, measuring tracking RMSE, final error, effort and 2% settling time (null if not reached). Test 81 kinematic round trips. Results describe an idealized numerical model, not a physical medical robot.

Run `python validation.py` after installing the core requirements. The Tests workflow also uploads the generated JSON and installed dependency versions as the **engineering-evidence** artifact. Results are computed, not hard-coded; artifacts expire after 30 days.

### Local dashboard container

```bash
docker build -f Dockerfile.dashboard -t medtech-dashboard .
docker run --rm -p 127.0.0.1:8501:8501 medtech-dashboard
```

Open http://127.0.0.1:8501. A manually triggered container smoke-test workflow is included. No public deployment is implied. See [security notes](SECURITY.md).


## V4 — Robotics and control workbench

Set a joint target → compare controllers → inspect robot geometry

```mermaid
flowchart LR
    N0["Target and parameters"]
    N1["PID or fuzzy controller"]
    N2["Numerical joint dynamics"]
    N3["Tracking and effort"]
    N0 --> N1 --> N2 --> N3
```

Project-specific accent, native light/dark mode, interactive engineering evidence and JSON export. The [Browser demonstration workflow](https://github.com/Devil-506/BioRobotics-Simulator/actions/workflows/browser.yml) generates real desktop and mobile screenshots by executing the main demo. Download the application-screenshots artifact from a successful run. Browser smoke checks are not a full usability audit.


## V5 — Damped least-squares trajectory tracking

Adds analytical two-link Jacobian, damped inverse velocity kinematics, joint-speed limiting, circular Cartesian trajectory tracking and numerical derivative/singularity tests. Run python trajectory.py to reproduce tracking metrics. This is a distinct idealized kinematics experiment, not a physical robot benchmark.
