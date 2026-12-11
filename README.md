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
