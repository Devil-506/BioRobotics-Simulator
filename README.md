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
