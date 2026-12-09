# Humanoid module — File overview and pseudocode

This document summarizes each file in the `humanoid` folder and provides concise visual pseudocode for the main behaviors.

---

**spawn.py**: Minimal spawn-only viewer that creates one humanoid environment and steps the sim.
- Purpose: Spawn scene, set camera, continuously step simulation.
- Key libs: `AppLauncher`, `SimulationContext`, `InteractiveScene`.

Pseudocode:
```
launch app
create SimulationContext(dt=0.005)
set camera view
create HumanoidSceneCfg(num_envs=1,...)
scene = InteractiveScene(scene_cfg)
sim.reset()
while app is running:
    sim.step()
app.close()
```

---

**README.md**: Human-readable usage guide and high-level explanation of teleoperation modes.
- Purpose: Explain modes: `differential_ik`, `each_joint`, `pink_xr`; list keyboard bindings and startup steps.
- No runtime code; documentation only.

---

**config/xr_cfg.py**: OpenXR / ALVR configuration for Quest 2 hand tracking.
- Purpose: Create `OpenXRDeviceCfg` for left/right wrist retargeters anchored to robot pelvis.
- Export: `make_quest2_handtracking_cfg(sim_device)` creating an `OpenXRDeviceCfg`.

Pseudocode:
```
define XR anchor params
make_quest2_handtracking_cfg(sim_device):
    return OpenXRDeviceCfg(
        teleop active,
        xr_cfg=QUEST2_ALVR_XR_CFG,
        retargeters=[Se3AbsRetargeterCfg(left hand), Se3AbsRetargeterCfg(right hand)]
    )
```

---

**config/keyboard_cfg_each_joint.py**: Key bindings & rates for per-joint keyboard control.
- Purpose: `HumanoidEachJointKeyboardCfg` dataclass with `bindings` mapping joints-to-key pairs and speeds.

---

**config/keyboard_cfg.py**: Key bindings & rates for Cartesian differential-IK keyboard control.
- Purpose: `HumanoidKeyboardCfg` dataclass with `left_bindings`, `right_bindings`, `torso_bindings`, speeds.

---

**humanoid_env.py**: Gym wrapper registration for environment class.
- Purpose: `HumanoidEnv` subclass of `ManagerBasedEnv` that binds `HumanoidEnvCfg`.
- Minimal code; the environment is configured by `HumanoidEnvCfg`.

Pseudocode:
```
class HumanoidEnv(ManagerBasedEnv):
    cfg: HumanoidEnvCfg
    def __init__(cfg):
        super().__init__(cfg)
```

---

**humanoid_cfg.py**: Articulation/setup configuration for the humanoid robot (USD path, initial pose, actuators).
- Purpose: `HUMANOID_CFG` ArticulationCfg containing `spawn` (usd path, physics), `init_state`, actuator groups (legs, feet, waist, arms).
- Important notes: fixed-base for upper-body experiments; actuator parameter dictionaries.

Pseudocode (structure):
```
HUMANOID_CFG = ArticulationCfg(
    spawn = UsdFileCfg(usd_path, rigid_props, articulation_props),
    init_state = InitialStateCfg(pos, rot, joint_pos, joint_vel),
    actuators = { 'legs': DCMotorCfg(...), 'feet': DCMotorCfg(...), 'waist': ImplicitActuatorCfg(...), 'arms': ImplicitActuatorCfg(...) },
    prim_path="/World/Robot"
)
```

---

**humanoid_env_cfg.py**: Environment configuration tying scene + sim to a spawn-only (MDP-free) env.
- Purpose: `HumanoidEnvCfg` (configclass) setting `scene` to `HumanoidSceneCfg`, simulation dt and render interval,
  and empty `actions`/`observations` managers since no MDP is defined.

Pseudocode:
```
class HumanoidEnvCfg(ManagerBasedEnvCfg):
    scene = HumanoidSceneCfg(...)
    sim = SimulationCfg(dt=0.005, render_interval=4)
    decimation = 1
    actions = {}
    observations = {}
```

---

**humanoid_scene_cfg.py**: Scene config defining ground, light, and robot asset spawn.
- Purpose: `HumanoidSceneCfg` (InteractiveSceneCfg) with ground plane, dome light, and robot replaced with `HUMANOID_CFG` prim path template.

Pseudocode:
```
class HumanoidSceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(...GroundPlaneCfg...)
    light = AssetBaseCfg(...DomeLightCfg...)
    robot = HUMANOID_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
```

---

**__init__.py**: Gym environment registration for spawn-only environment.
- Purpose: Register `Isaac-Humanoid-Spawn-v0` to use `HumanoidEnvCfg` entry point.

Pseudocode:
```
gym.register(id="Isaac-Humanoid-Spawn-v0", entry_point="isaaclab.envs:ManagerBasedEnv", kwargs={ env_cfg_entry_point: '...HumanoidEnvCfg'})
```

---

Teleoperation folder `teleop/` files:

**teleop/pink_controller.py**: Pinocchio + Pink-based whole-body IK wrapper (used standalone).
- Purpose: Build Pinocchio robot model from URDF, create Pink `FrameTask`s for left/right wrists and `PostureTask`, solve IK to produce joint targets.
- Key methods: `reset()`, `sync_from_isaac(joint_positions, joint_names)`, `set_targets(...)`, `solve()`, `get_joint_targets(...)`, `step(...)`.

Pseudocode:
```
class HumanoidPinkController:
    init(urdf_path,...):
        robot = build pinocchio model
        q = neutral
        setup left_task, right_task, posture_task
    reset(): set q to neutral
    sync_from_isaac(joint_positions, joint_names): copy measured joints into q
    set_targets(left_pos, left_quat, right_pos, right_quat): set FrameTask targets
    solve(): dq = solve_ik(configuration, tasks); integrate configuration
    get_joint_targets(names): read q values for requested joint names
    step(...): sync, set targets, solve, return joint targets
```

---

**teleop/keyboard.py**: Cartesian keyboard teleoperation device for differential IK.
- Purpose: Capture held keys using Omniverse input, produce per-step `HumanoidKeyboardCommand` containing left/right delta pose (6-d vector) and torso joint increments.
- API: `add_reset_callback`, `reset`, `advance(dt)` returns command.

Pseudocode:
```
class KeyboardTeleop:
    init(cfg): subscribe to keyboard events
    advance(dt): compute left_delta = cartesian_delta(left_bindings, dt)
                   compute right_delta = cartesian_delta(right_bindings, dt)
                   compute torso_delta from pressed torso keys
                   return HumanoidKeyboardCommand(left_delta, right_delta, torso_delta)
    _on_keyboard_event(event): update _pressed_keys; call reset callbacks on SPACE
```

---

**teleop/handtracking.py**: Read validated Quest wrist poses from ALVR/OpenXR via device factory.
- Purpose: Use `create_teleop_device` with `make_quest2_handtracking_cfg` and provide `advance()` that returns (left, right) wrist pose tensors in `xyz + wxyz` format or `None` if invalid.

Pseudocode:
```
class Quest2HandTracking:
    init(sim_device, reset_callback): create device
    advance(): command = device.advance()
               if not tensor or size < 14: return None
               left = command[:7], right = command[7:14]
               if left or right look like invalid default pose: return None
               return left.unsqueeze(0), right.unsqueeze(0)
```

---

**teleop/devices.py**: (empty)
- Purpose: placeholder for shared teleop-device helpers (currently empty file).

---

**teleop/keyboard_each_joint.py**: Per-joint keyboard teleoperation producing joint increments vector.
- Purpose: Map configured joint -> (positive, negative) key pairs; on `advance(dt)` return a delta vector for all joints.

Pseudocode:
```
class EachJointKeyboardTeleop:
    init(joint_names, cfg): build joint index map; subscribe to keyboard
    advance(dt): delta = zeros(len(joint_names))
                  for each binding: compute direction = (posKeyPressed) - (negKeyPressed)
                     speed = torso_speed if waist_... else arm_speed
                     delta[joint_id] = direction * speed * dt
                  return delta
```

---

**teleop/pink_xr_controller.py**: Pink IK controller integrating OpenXR wrist targets into whole-upper-body IK.
- Purpose: Use `PinkIKController` (isaaclab.controllers.pink_ik) to jointly solve waist + both arms for given world-space wrist targets, transforming OpenXR world poses into pelvis-local Pink frame.
- Key methods: `reset()`, `set_world_targets(left_pose, right_pose)`, `current_wrist_world_poses()`, `compute(dt)` returning joint targets.

Pseudocode:
```
class HumanoidPinkXRController:
    init(scene, urdf_path, mesh_path, device): find controlled joints, build LocalFrameTask for wrists, create PinkIKController
    reset(): reinitialize tasks from robot current poses
    set_world_targets(left_pose, right_pose): convert world->pelvis frame and set LocalFrameTask targets
    compute(dt): read current joint positions; return controller.compute(current, dt)
```

---

**teleop/teleop.py**: Entry point script to run the teleoperation app with different modes.
- Purpose: Parse CLI args, launch Isaac Lab app, build scene, and run one of `run_differential_ik`, `run_each_joint`, `run_pink_xr` loops.
- Each run loop:
  - resets robot, creates keyboard/IK devices, reads commands each sim step, applies computed joint targets, steps sim, updates scene.

Pseudocode (high-level):
```
parse args
launch App
build SimulationContext, InteractiveScene
if mode == differential_ik: run_differential_ik(sim, scene)
elif mode == each_joint: run_each_joint(...)
else: run_pink_xr(...)
```

---

**teleop/retargeter.py**: (empty)
- Purpose: placeholder for retargeting utilities (file exists but no code).

---

**teleop/bimanual_diff_ik.py**: Adapter that runs independent DifferentialIK controllers for left and right arms.
- Purpose: Create two `_Arm` objects with `DifferentialIKController` instances, initialize from scene joint lists, maintain persistent wrist goals in frame of root, and compute joint-space targets when given relative 6-DOF deltas.

Pseudocode:
```
class BimanualDifferentialIK:
    init(scene, device): left = _make_arm(...left pattern...), right = _make_arm(...)
    reset(): reset controllers and clear stored targets
    compute(left_delta, right_delta): return _compute_arm(left, left_delta), _compute_arm(right, right_delta)
    _compute_arm(arm, delta): read ee_pose_b, jacobian, joint_pos
                        if arm.target_pos is None: init targets from measured pose
                        if has command: apply_delta_pose to stored target
                        set arm.controller.command = [pos, quat]
                        return arm.controller.compute(...)
```

---

Notes / TODOs:
- `teleop/devices.py` and `teleop/retargeter.py` are empty and can be removed or filled with shared helpers if intended.
- `pink_controller.py` (Pinocchio+Pink) and `pink_xr_controller.py` (Pink wrapper using IsaacLab controller) overlap conceptually; the former is a standalone Pink example, the latter integrates into IsaacLab's `PinkIKController` abstraction.

---

End of document.

