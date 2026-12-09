"""Run keyboard-only torso and bimanual teleoperation.

Usage from the IsaacLab repository root::

    ./isaaclab.sh -p source/isaaclab_tasks/isaaclab_tasks/manager_based/\
manipulation/humanoid/teleop/teleop.py
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Keyboard teleoperation for a humanoid upper body.")
parser.add_argument("--usd_path", type=str, default=None, help="Override the humanoid USD path.")
parser.add_argument(
    "--control_mode",
    choices=("differential_ik", "each_joint", "pink_xr"),
    default="differential_ik",
    help="Use Cartesian differential IK or direct individual-joint keyboard control.",
)
parser.add_argument(
    "--urdf_path",
    type=str,
    default="/home/rathore/Downloads/g1_description/urdf/humanoid_intern.urdf",
    help="URDF used by Pink IK in pink_xr mode.",
)
parser.add_argument(
    "--mesh_path",
    type=str,
    default="/home/rathore/Downloads",
    help="Package/mesh directory used by Pink IK in pink_xr mode.",
)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

if args_cli.control_mode == "pink_xr":
    # Pinocchio must be imported before Kit so Isaac Lab's version wins, and
    # AppLauncher selects the OpenXR experience automatically.
    import pinocchio  # noqa: F401

    args_cli.xr = True

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch

import isaaclab.sim as sim_utils
from isaaclab.scene import InteractiveScene
from isaaclab.sim import SimulationContext
from isaaclab.utils.math import apply_delta_pose

from isaaclab_tasks.manager_based.manipulation.humanoid.humanoid_scene_cfg import HumanoidSceneCfg
from isaaclab_tasks.manager_based.manipulation.humanoid.teleop.bimanual_diff_ik import BimanualDifferentialIK
from isaaclab_tasks.manager_based.manipulation.humanoid.teleop.keyboard import KeyboardTeleop
from isaaclab_tasks.manager_based.manipulation.humanoid.teleop.keyboard_each_joint import EachJointKeyboardTeleop

if args_cli.control_mode == "pink_xr":
    from isaaclab_tasks.manager_based.manipulation.humanoid.teleop.handtracking import Quest2HandTracking
    from isaaclab_tasks.manager_based.manipulation.humanoid.teleop.pink_xr_controller import HumanoidPinkXRController


def reset_robot(scene: InteractiveScene) -> torch.Tensor:
    """Restore the configured robot pose and return its joint target."""
    robot = scene["robot"]
    root_state = robot.data.default_root_state.clone()
    root_state[:, :3] += scene.env_origins
    robot.write_root_pose_to_sim(root_state[:, :7])
    robot.write_root_velocity_to_sim(root_state[:, 7:])
    joint_target = robot.data.default_joint_pos.clone()
    robot.write_joint_state_to_sim(joint_target, robot.data.default_joint_vel.clone())
    robot.set_joint_position_target(joint_target)
    scene.reset()
    return joint_target


def run_differential_ik(sim: SimulationContext, scene: InteractiveScene) -> None:
    """Apply Cartesian keyboard commands through bimanual differential IK."""
    robot = scene["robot"]
    sim_dt = sim.get_physics_dt()
    joint_target = reset_robot(scene)
    keyboard = KeyboardTeleop()
    ik = BimanualDifferentialIK(scene, sim.device)
    torso_ids, torso_names = robot.find_joints("waist_.*_joint", preserve_order=True)
    reset_pending = False

    def reset_from_keyboard() -> None:
        nonlocal joint_target, reset_pending
        joint_target = reset_robot(scene)
        keyboard.reset()
        ik.reset()
        reset_pending = True
        print("[INFO] Humanoid pose reset.")

    keyboard.add_reset_callback(reset_from_keyboard)

    while simulation_app.is_running():
        if reset_pending:
            # Step once so body poses and Jacobians reflect the reset state
            # before capturing new persistent IK goals.
            robot.set_joint_position_target(joint_target)
            scene.write_data_to_sim()
            sim.step()
            scene.update(sim_dt)
            reset_pending = False
            continue
        command = keyboard.advance(sim_dt)
        left_delta = torch.as_tensor(command.left_delta_pose, device=sim.device).unsqueeze(0)
        right_delta = torch.as_tensor(command.right_delta_pose, device=sim.device).unsqueeze(0)
        left_target, right_target = ik.compute(left_delta, right_delta)

        # IK controls the arms; the torso remains an explicit keyboard joint command.
        joint_target[:, ik.left.joint_ids] = left_target
        joint_target[:, ik.right.joint_ids] = right_target
        for joint_id, joint_name in zip(torso_ids, torso_names):
            joint_target[:, joint_id] += command.torso_delta.get(joint_name, 0.0)
        joint_target.clamp_(robot.data.soft_joint_pos_limits[..., 0], robot.data.soft_joint_pos_limits[..., 1])

        robot.set_joint_position_target(joint_target)
        scene.write_data_to_sim()
        sim.step()
        scene.update(sim_dt)


def run_each_joint(sim: SimulationContext, scene: InteractiveScene) -> None:
    """Apply persistent position targets from the individual-joint keyboard."""
    robot = scene["robot"]
    sim_dt = sim.get_physics_dt()
    joint_target = reset_robot(scene)
    keyboard = EachJointKeyboardTeleop(robot.joint_names)

    def reset_from_keyboard() -> None:
        nonlocal joint_target
        joint_target = reset_robot(scene)
        keyboard.reset()
        print("[INFO] Humanoid pose reset.")

    keyboard.add_reset_callback(reset_from_keyboard)

    while simulation_app.is_running():
        delta = torch.as_tensor(keyboard.advance(sim_dt), device=sim.device).unsqueeze(0)
        joint_target += delta
        joint_target.clamp_(robot.data.soft_joint_pos_limits[..., 0], robot.data.soft_joint_pos_limits[..., 1])
        robot.set_joint_position_target(joint_target)
        scene.write_data_to_sim()
        sim.step()
        scene.update(sim_dt)


def run_pink_xr(sim: SimulationContext, scene: InteractiveScene) -> None:
    """Combine Quest tracking and persistent keyboard offsets through Pink IK."""
    robot = scene["robot"]
    sim_dt = sim.get_physics_dt()
    joint_target = reset_robot(scene)
    reset_requested = False

    def request_reset() -> None:
        nonlocal reset_requested
        reset_requested = True

    pink = HumanoidPinkXRController(scene, args_cli.urdf_path, args_cli.mesh_path, sim.device)
    handtracking = Quest2HandTracking(sim.device, request_reset)
    keyboard = KeyboardTeleop()
    keyboard.add_reset_callback(request_reset)
    tracked_left, tracked_right = pink.current_wrist_world_poses()
    left_keyboard_offset = torch.zeros(1, 6, device=sim.device)
    right_keyboard_offset = torch.zeros(1, 6, device=sim.device)
    print("[INFO] Pink XR + keyboard ready. Keyboard offsets remain active until reset.")

    while simulation_app.is_running():
        if reset_requested:
            joint_target = reset_robot(scene)
            handtracking.reset()
            robot.set_joint_position_target(joint_target)
            scene.write_data_to_sim()
            sim.step()
            scene.update(sim_dt)
            pink.reset()
            keyboard.reset()
            tracked_left, tracked_right = pink.current_wrist_world_poses()
            left_keyboard_offset.zero_()
            right_keyboard_offset.zero_()
            reset_requested = False
            continue

        wrist_poses = handtracking.advance()
        if wrist_poses is not None:
            tracked_left, tracked_right = wrist_poses

        keyboard_command = keyboard.advance(sim_dt)
        left_keyboard_offset += torch.as_tensor(keyboard_command.left_delta_pose, device=sim.device).unsqueeze(0)
        right_keyboard_offset += torch.as_tensor(keyboard_command.right_delta_pose, device=sim.device).unsqueeze(0)
        left_target_pos, left_target_quat = apply_delta_pose(
            tracked_left[:, :3], tracked_left[:, 3:], left_keyboard_offset
        )
        right_target_pos, right_target_quat = apply_delta_pose(
            tracked_right[:, :3], tracked_right[:, 3:], right_keyboard_offset
        )
        pink.set_world_targets(
            torch.cat((left_target_pos, left_target_quat), dim=-1),
            torch.cat((right_target_pos, right_target_quat), dim=-1),
        )
        pink_target = pink.compute(sim_dt)
        joint_target[:, pink.controlled_joint_ids] = pink_target
        joint_target.clamp_(robot.data.soft_joint_pos_limits[..., 0], robot.data.soft_joint_pos_limits[..., 1])
        robot.set_joint_position_target(joint_target)
        scene.write_data_to_sim()
        sim.step()
        scene.update(sim_dt)


def main() -> None:
    """Create a single object-free scene and start teleoperation."""
    scene_cfg = HumanoidSceneCfg(num_envs=1, env_spacing=2.0, clone_in_fabric=False)
    if args_cli.usd_path:
        scene_cfg.robot.spawn.usd_path = args_cli.usd_path

    sim = SimulationContext(sim_utils.SimulationCfg(dt=0.005, render_interval=4, device=args_cli.device))
    sim.set_camera_view(eye=[3.0, 3.0, 2.0], target=[0.0, 0.0, 1.0])
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    print("[INFO] Humanoid loaded; focus the simulator window to use the keyboard.")
    if args_cli.control_mode == "differential_ik":
        run_differential_ik(sim, scene)
    elif args_cli.control_mode == "each_joint":
        run_each_joint(sim, scene)
    else:
        run_pink_xr(sim, scene)


if __name__ == "__main__":
    main()
    simulation_app.close()
