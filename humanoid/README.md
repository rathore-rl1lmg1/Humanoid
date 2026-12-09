# Humanoid torso and bimanual keyboard control

This folder provides an object-free Isaac Lab scene for a fixed-base humanoid, two keyboard teleoperation modes, and
Quest 2 hand tracking through ALVR/OpenXR and Pink IK.
The scene contains only the humanoid, ground plane, and light. The fixed base is intentional because no balance or
locomotion controller is active.

## Environment

Run commands from the IsaacLab repository root using an environment in which Isaac Lab and Isaac Sim are installed:

```bash
conda activate env_isaaclab
```

The default robot USD is configured in `humanoid_cfg.py`. Override it at runtime when needed:

```bash
python source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/teleop/teleop.py \
  --usd_path /absolute/path/to/humanoid.usd
```

## Differential-IK teleoperation

This is the default mode. It uses the PhysX Jacobians and independent damped-least-squares differential-IK
controllers for `left_rubber_hand` and `right_rubber_hand`.

```bash
python source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/teleop/teleop.py \
  --control_mode differential_ik
```

The last wrist goal is persistent: after a key is released, IK continues driving and holding that pose until another
Cartesian command changes it. `Space` restores the configured initial pose and clears both held IK goals.

| Target | Translation keys | Rotation keys |
|---|---|---|
| Left wrist | `W/S` x, `A/D` y, `R/F` z | `Q/E` roll, `Z/X` pitch, `C/V` yaw |
| Right wrist | `I/K` x, `J/L` y, `U/O` z | `Y/H` roll, `N/M` pitch, `,/.` yaw |
| Torso | Left/Right yaw, Up/Down pitch, `[/]` roll | — |

Cartesian rates can be changed in `config/keyboard_cfg.py`. The IK smoothing settings (DLS damping, step gain,
maximum joint step per physics step, and how far the wrist goal may lead the hand) are at the top of
`teleop/bimanual_diff_ik.py`.

The current humanoid asset uses fixed `left_rubber_hand` and `right_rubber_hand` links and does not expose actuated
finger or gripper joints. Gripper commands are therefore intentionally not part of this controller. Add matching
articulation joints to the robot asset before configuring a hand actuator or open/close command.

## Individual-joint teleoperation

This mode directly increments persistent joint-position targets. Releasing a key holds the last commanded joint
position.

```bash
python source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/teleop/teleop.py \
  --control_mode each_joint
```

| Group | Keys |
|---|---|
| Torso | Left/Right yaw, Up/Down pitch, PageUp/PageDown roll |
| Left shoulder | `W/S` pitch, `A/D` roll, `Q/E` yaw |
| Left elbow | `R/F` |
| Left wrist | `Z/X` roll, `C/V` pitch, `T/G` yaw |
| Right shoulder | `I/K` pitch, `J/L` roll, `U/O` yaw |
| Right elbow | `P/;` |
| Right wrist | `N/M` roll, `,/.` pitch, `]/[` yaw |

Joint bindings and rates can be changed in `config/keyboard_cfg_each_joint.py`. Press `Space` to reset.

## Meta Quest 2 hand tracking with ALVR and Pink IK

Pink solves both wrist pose tasks together using the waist and both seven-joint arms. Tracked targets are expressed in
the robot pelvis frame, and invalid OpenXR startup poses are ignored. If tracking is temporarily lost, the last valid
wrist goals remain active.

The Cartesian keyboard is active in the same `pink_xr` process. Its commands are accumulated as persistent offsets on
top of the Quest wrist poses. If no valid Quest tracking has arrived yet, keyboard control starts from the robot's
current wrist poses. The keyboard uses the same Cartesian bindings as differential-IK mode:

| Target | Translation keys | Rotation keys |
|---|---|---|
| Left wrist | `W/S` x, `A/D` y, `R/F` z | `Q/E` roll, `Z/X` pitch, `C/V` yaw |
| Right wrist | `I/K` x, `J/L` y, `U/O` z | `Y/H` roll, `N/M` pitch, `,/.` yaw |

Press `Space` to reset the humanoid and clear all keyboard offsets.

### Combined XR and keyboard behavior

| Input state | Pink target behavior |
|---|---|
| Quest tracking active, no keyboard input | Pink follows both tracked wrists. |
| Quest tracking active, keyboard input | The persistent keyboard offset is added to each tracked wrist pose. |
| Quest tracking temporarily lost | Pink holds the last valid tracked wrist poses and existing keyboard offsets. |
| Quest tracking has not connected | Keyboard commands start from the humanoid's current wrist poses. |
| `Space` or OpenXR `RESET` | Robot pose, tracked reference, Pink goals, and keyboard offsets are reset. |

Keyboard translation and rotation offsets remain after their keys are released. Moving the tracked Quest hand later
does not erase them; the stored offset is applied to each new tracked pose. In `pink_xr` mode, Pink optimizes the waist
as part of its combined two-hand solution, so the keyboard torso keys are intentionally not applied in this mode.
Use `--control_mode each_joint` when explicit keyboard control of individual waist joints is required.

Before starting Isaac Lab:

1. Start SteamVR on the computer and make SteamVR the active OpenXR runtime.
2. Start the ALVR server and connect the Quest 2 ALVR client.
3. Enable Quest hand tracking and ALVR hand/skeleton tracking. Controller-only emulation does not provide the 26-joint
   hand data consumed by this mode.
4. Keep the headset and both hands visible until SteamVR reports active tracking.

Run:

```bash
python source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/teleop/teleop.py \
  --control_mode pink_xr
```

The script automatically enables Isaac Lab's OpenXR experience. Pink uses these defaults:

```text
URDF: /home/rathore/Downloads/g1_description/urdf/humanoid_intern.urdf
Mesh/package search path: /home/rathore/Downloads
```

Override them when required:

```bash
python source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/teleop/teleop.py \
  --control_mode pink_xr \
  --urdf_path /absolute/path/to/humanoid.urdf \
  --mesh_path /absolute/path/to/package/root
```

The XR anchor is configured in `config/xr_cfg.py`. Change `anchor_pos` if the humanoid appears too high, low, close,
or far away in the headset. The `RESET` OpenXR teleoperation event restores the humanoid and re-anchors the Pink wrist
goals to the reset pose.

## Spawn-only scene

Use the spawn script to inspect the robot without teleoperation or manipulation objects:

```bash
python source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/spawn.py
```

`spawn.py` creates one humanoid environment and continuously steps the simulation. It does not apply keyboard,
IK, or manipulation commands.

## Main files

- `humanoid_cfg.py`: articulation, actuator, initial-pose, and fixed-base configuration.
- `humanoid_scene_cfg.py`: object-free ground, light, and robot scene.
- `spawn.py`: minimal spawn-only viewer.
- `teleop/teleop.py`: application entry point and control-mode selection.
- `teleop/bimanual_diff_ik.py`: persistent bimanual differential-IK goals.
- `teleop/pink_xr_controller.py`: joint Pink solve for waist and both arms.
- `teleop/handtracking.py`: validated Quest/OpenXR wrist-pose input.
- `teleop/keyboard.py`: Cartesian keyboard input.
- `teleop/keyboard_each_joint.py`: individual-joint keyboard input.
- `config/keyboard_cfg.py`: Cartesian bindings and rates.
- `config/keyboard_cfg_each_joint.py`: individual-joint bindings and rates.
- `config/xr_cfg.py`: Quest 2/ALVR OpenXR anchor and wrist retargeters.
