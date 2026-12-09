"""Spawn the humanoid and print everything needed to adapt the teleop code to it.

Prints the USD prim tree under the robot, every joint (index, name, limits, default position) and every body
(link) name. Use the names it prints to fill in humanoid_cfg.py, the keyboard configs and the IK end effectors.

Usage from the IsaacLab root::

    ./isaaclab.sh -p source/isaaclab_tasks/isaaclab_tasks/manager_based/manipulation/humanoid/spawn.py \
        --usd_path /path/to/your_humanoid.usd
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Spawn the humanoid and list its prims, joints and bodies.")
parser.add_argument("--usd_path", type=str, default=None, help="Robot USD (default: humanoid_cfg.py).")
parser.add_argument("--num_envs", type=int, default=1, help="Number of robots to spawn.")
parser.add_argument("--max_depth", type=int, default=6, help="Depth of the printed prim tree.")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import isaaclab.sim as sim_utils
import omni.usd
from isaaclab.scene import InteractiveScene
from isaaclab.sim import SimulationContext

from isaaclab_tasks.manager_based.manipulation.humanoid.humanoid_scene_cfg import HumanoidSceneCfg


def print_prim_tree(root_path: str, max_depth: int) -> None:
    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(root_path)
    print(f"\n=== USD prim tree under {root_path} (depth <= {max_depth}) ===")

    def walk(prim, depth):
        if depth > max_depth:
            return
        print(f"{'  ' * depth}{prim.GetPath()}  [{prim.GetTypeName() or '-'}]")
        for child in prim.GetChildren():
            walk(child, depth + 1)

    walk(root, 0)


def main() -> None:
    scene_cfg = HumanoidSceneCfg(num_envs=args_cli.num_envs, env_spacing=2.0, clone_in_fabric=False)
    if args_cli.usd_path:
        scene_cfg.robot.spawn.usd_path = args_cli.usd_path

    sim = SimulationContext(sim_utils.SimulationCfg(dt=0.005, device=args_cli.device))
    sim.set_camera_view(eye=(3.0, 3.0, 2.0), target=(0.0, 0.0, 1.0))
    scene = InteractiveScene(scene_cfg)
    sim.reset()

    robot = scene["robot"]
    print_prim_tree("/World/envs/env_0/Robot", args_cli.max_depth)

    limits = robot.data.joint_pos_limits[0]
    default = robot.data.default_joint_pos[0]
    print(f"\n=== {robot.num_joints} joints (index, name, lower, upper, default) [rad or m] ===")
    for i, name in enumerate(robot.joint_names):
        print(f"{i:3d}  {name:40s} {limits[i, 0]:+8.3f} {limits[i, 1]:+8.3f}   default {default[i]:+.3f}")

    print(f"\n=== {robot.num_bodies} bodies (index, name) ===")
    for i, name in enumerate(robot.body_names):
        print(f"{i:3d}  {name}")

    print(f"\nFixed base: {robot.is_fixed_base}")
    print("Robot spawned. Close the window (or Ctrl+C) to quit.")

    while simulation_app.is_running():
        sim.step()


if __name__ == "__main__":
    main()
    simulation_app.close()
