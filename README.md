# Humanoid for Isaac Lab

This repository is for algorithm development for a humanoid in Isaac Lab, growing toward full loco-manipulation. Current contents: a fixed-base humanoid torso
with two teleoperation modes:

- **Keyboard**: Cartesian wrist control with damped-least-squares differential IK, or joint-by-joint control.
- **Quest 2 hand tracking**: ALVR/OpenXR input retargeted with Pink IK.

Full usage, key maps and options are in [`humanoid/README.md`](humanoid/README.md) and
[`humanoid/HUMANOID_DOC.md`](humanoid/HUMANOID_DOC.md).

## Install

The package lives inside Isaac Lab's task tree. Copy (or symlink) the `humanoid` folder into an Isaac Lab checkout:

```bash
cp -r humanoid <IsaacLab>/source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid
```

and register it in `<IsaacLab>/source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/__init__.py`:

```python
from .humanoid import *
```

Extra Python packages for the hand-tracking mode: `pin` (pinocchio) and `pin-pink`.

## Robot assets

The robot USD and URDF are **not** included. Point the code at your own files:

- USD: `usd_path` in `humanoid/humanoid_cfg.py`, or `--usd_path` on `teleop/teleop.py`
- URDF (Pink IK): `--urdf_path` on `teleop/teleop.py`

## Run

From the Isaac Lab root:

```bash
./isaaclab.sh -p source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/teleop/teleop.py \
  --control_mode differential_ik --usd_path /path/to/humanoid.usd
```

## License

MIT, see [LICENSE](LICENSE).
