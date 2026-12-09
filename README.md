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

## Using it with your own humanoid

The code ships configured for a G1-style humanoid, but nothing in it is specific to one robot except names: joint
names, link names and the USD/URDF paths. Bring up a new humanoid in four steps, each one checking the previous.
All commands run from the Isaac Lab root; `H=source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid`.

### Step 1: spawn the robot and list its names

Point `usd_path` in `humanoid/humanoid_cfg.py` at your robot (or pass `--usd_path`), then run:

```bash
./isaaclab.sh -p $H/spawn.py --usd_path /path/to/your_humanoid.usd
```

The robot appears standing on the ground (fixed base, so it cannot fall), and the terminal prints:

- the USD prim tree under `/World/envs/env_0/Robot` (use `--max_depth` to see more or less)
- every joint: index, name, lower/upper limit and default position
- every body (link) name, which is where you find the hand/wrist links for IK and the base link (e.g. `pelvis`)

Keep this output open; steps 2 to 4 copy names from it.

Now edit `humanoid/humanoid_cfg.py` for your robot:

- `init_state`: spawn height `pos` (feet just touching the ground), `rot`, and starting `joint_pos`
- `actuators`: one group per body part with `joint_names_expr` regexes that match your joint names, and stiffness,
  damping and effort/velocity limits from your motor data sheet

Re-run `spawn.py` until the robot spawns in a sensible pose and holds it without shaking.

### Step 2: move each joint by hand

```bash
./isaaclab.sh -p $H/teleop/teleop.py --control_mode each_joint --usd_path /path/to/your_humanoid.usd
```

Edit `humanoid/config/keyboard_cfg_each_joint.py`: map each of your waist and arm joint names (from step 1) to a
pair of keys. Joints you do not list are held still; names that do not exist are reported as a warning.

Use it to check, one joint at a time, that:

- every joint moves the body part you expect, in the direction you expect
- the limits stop the joint at the right place (targets are clamped to 90 % of the limits)
- the gains hold the arm without sagging or vibrating; if not, go back to the actuators in step 1

`Space` returns to the start pose.

### Step 3: Cartesian control with differential IK

```bash
./isaaclab.sh -p $H/teleop/teleop.py --control_mode differential_ik --usd_path /path/to/your_humanoid.usd
```

This moves each hand in x/y/z and roll/pitch/yaw and solves both arms with damped-least-squares IK on the PhysX
Jacobian, so it needs no URDF. Set your names in:

- `humanoid/teleop/bimanual_diff_ik.py`: the hand links (`left_rubber_hand` / `right_rubber_hand`) and the 7 arm
  joints per side (built from `left_.*_joint` / `right_.*_joint` with shoulder pitch/roll/yaw, elbow, wrist
  roll/pitch/yaw; change the list if your arm has a different chain)
- `humanoid/config/keyboard_cfg.py`: the torso joints in `torso_bindings`
- `humanoid/teleop/teleop.py`: the torso joint regex `waist_.*_joint`

If a hand drifts, shakes or lags, tune `dls_lambda`, `step_gain`, `max_joint_step` and `max_goal_lead` at the top of
`BimanualDifferentialIK`.

### Step 4: whole-upper-body Pink IK with VR hand tracking

```bash
./isaaclab.sh -p $H/teleop/teleop.py --control_mode pink_xr \
  --usd_path /path/to/your_humanoid.usd --urdf_path /path/to/your_humanoid.urdf --mesh_path /path/to/meshes
```

Pink (pinocchio) solves both hands, the waist and the arms together, with a posture task that keeps the rest of
the body near its start pose. Your hand poses come from a Meta Quest 2 through ALVR and OpenXR; the keyboard keys
of step 3 add offsets on top. It needs a URDF of the **same** robot as the USD (same joint and link names). Set your
names in `humanoid/teleop/pink_xr_controller.py`:

- the controlled joint list (waist + both arms)
- the hand frames (`left_rubber_hand` / `right_rubber_hand`) and the base frame (`pelvis`)
- the posture-task joints

Adjust `anchor_pos` in `humanoid/config/xr_cfg.py` if the robot appears too high, low, near or far in the headset.

### Step 5: record demonstrations for training

Once step 3 or 4 drives your robot well, its teleoperation is what you record to build a dataset for imitation
learning (for example with Isaac Lab Mimic or robomimic): per step, the joint positions and velocities, the hand
poses, the commanded joint targets and (with objects in the scene) camera images and object poses.

**Recording is not in this repository yet**; it is the next addition. Until then, the joint targets that
`teleop.py` sends with `robot.set_joint_position_target(...)` each step are the actions to save.

### Names to change for a new robot

| File | What to set |
|---|---|
| `humanoid_cfg.py` | `usd_path`, `init_state`, actuator groups and gains |
| `config/keyboard_cfg_each_joint.py` | key pair per joint |
| `config/keyboard_cfg.py` | torso joints |
| `teleop/teleop.py` | torso regex, default `--urdf_path` / `--mesh_path` |
| `teleop/bimanual_diff_ik.py` | hand links, arm joint chain |
| `teleop/pink_xr_controller.py` | controlled joints, hand and base frames, posture joints |
| `config/xr_cfg.py` | headset anchor position |

## License

Apache License 2.0, see [LICENSE](LICENSE). Copyright 2026 [rathore-rl1lmg1](https://github.com/rathore-rl1lmg1).
