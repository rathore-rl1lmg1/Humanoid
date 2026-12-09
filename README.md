# Humanoid for Isaac Lab

Algorithm development for a humanoid robot in [Isaac Lab](https://github.com/isaac-sim/IsaacLab), working toward
full loco-manipulation.

The first stage is the **upper body**: a fixed-base humanoid torso with two arms, and a set of teleoperation
programs to drive it, test it and collect demonstrations for training torso and arm skills.

### Teleoperation programs

| Mode (`--control_mode`) | Input | How it moves the robot |
|---|---|---|
| `differential_ik` (default) | Keyboard | Moves each wrist in x/y/z and roll/pitch/yaw; damped-least-squares differential IK solves both arms, and the torso has its own yaw/pitch/roll keys. A wrist holds its last goal after you release the key. |
| `each_joint` | Keyboard | Select one joint at a time and jog it directly, for checking joint ranges and poses |
| `pink_xr` | Meta Quest 2 (ALVR + OpenXR) | Your hand poses are retargeted to the robot's wrists and solved with Pink (pinocchio) IK |

All three modes share one scene (robot, ground, light; no objects) and start from `teleop/teleop.py`.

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
