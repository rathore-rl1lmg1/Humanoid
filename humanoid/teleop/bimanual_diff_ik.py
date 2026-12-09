"""Two-arm differential IK adapter for the humanoid articulation."""

from __future__ import annotations

from dataclasses import dataclass

import torch

from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
from isaaclab.managers import SceneEntityCfg
from isaaclab.scene import InteractiveScene
from isaaclab.utils.math import apply_delta_pose, matrix_from_quat, quat_inv, subtract_frame_transforms


@dataclass
class _Arm:
    controller: DifferentialIKController
    joint_ids: list[int]
    body_id: int
    jacobian_body_id: int
    jacobian_joint_ids: list[int]
    target_pos: torch.Tensor | None = None
    target_quat: torch.Tensor | None = None


class BimanualDifferentialIK:
    """Run independent damped-least-squares IK for the two G1 wrists."""

    # DLS damping. The default of 0.01 gives very large joint steps near singular arm poses.
    dls_lambda = 0.1
    # Fraction of the IK step applied each physics step. Applying the full step every 5 ms
    # makes the arm overshoot and oscillate.
    step_gain = 0.25
    # Largest joint change allowed per physics step (rad), i.e. 3 rad/s at dt = 0.005 s.
    max_joint_step = 0.015
    # How far the wrist goal may lead the measured wrist (m). Stops the goal running away
    # when a key is held at the edge of the workspace.
    max_goal_lead = 0.08

    def __init__(self, scene: InteractiveScene, device: str):
        self.robot = scene["robot"]
        self.device = device
        self.left = self._make_arm(scene, "left_.*_joint", "left_rubber_hand")
        self.right = self._make_arm(scene, "right_.*_joint", "right_rubber_hand")

    def _make_arm(self, scene: InteractiveScene, joint_pattern: str, body_name: str) -> _Arm:
        entity = SceneEntityCfg(
            "robot",
            joint_names=[
                joint_pattern.replace(".*", "shoulder_pitch"),
                joint_pattern.replace(".*", "shoulder_roll"),
                joint_pattern.replace(".*", "shoulder_yaw"),
                joint_pattern.replace(".*", "elbow"),
                joint_pattern.replace(".*", "wrist_roll"),
                joint_pattern.replace(".*", "wrist_pitch"),
                joint_pattern.replace(".*", "wrist_yaw"),
            ],
            body_names=[body_name],
            preserve_order=True,
        )
        entity.resolve(scene)
        body_id = entity.body_ids[0]
        if self.robot.is_fixed_base:
            jacobian_body_id = body_id - 1
            jacobian_joint_ids = entity.joint_ids
        else:
            # PhysX prepends the six floating-base DOFs to Jacobian columns.
            # Articulation joint indices do not include those columns.
            jacobian_body_id = body_id
            jacobian_joint_ids = [joint_id + 6 for joint_id in entity.joint_ids]
        cfg = DifferentialIKControllerCfg(
            command_type="pose",
            use_relative_mode=False,
            ik_method="dls",
            ik_params={"lambda_val": self.dls_lambda},
        )
        controller = DifferentialIKController(cfg, num_envs=scene.num_envs, device=self.device)
        return _Arm(controller, entity.joint_ids, body_id, jacobian_body_id, jacobian_joint_ids)

    def reset(self) -> None:
        self.left.controller.reset()
        self.right.controller.reset()
        self.left.target_pos = None
        self.left.target_quat = None
        self.right.target_pos = None
        self.right.target_quat = None

    def compute(self, left_delta: torch.Tensor, right_delta: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Compute left and right arm position targets from relative pose commands."""
        left_target = self._compute_arm(self.left, left_delta)
        right_target = self._compute_arm(self.right, right_delta)
        return left_target, right_target

    def _compute_arm(self, arm: _Arm, delta_pose: torch.Tensor) -> torch.Tensor:
        ee_pose_w = self.robot.data.body_pose_w[:, arm.body_id]
        root_pose_w = self.robot.data.root_pose_w
        ee_pos_b, ee_quat_b = subtract_frame_transforms(
            root_pose_w[:, :3], root_pose_w[:, 3:7], ee_pose_w[:, :3], ee_pose_w[:, 3:7]
        )
        jacobian = self.robot.root_physx_view.get_jacobians()[
            :, arm.jacobian_body_id, :, arm.jacobian_joint_ids
        ].clone()
        # PhysX reports Jacobians in world axes, while ee_pos_b/ee_quat_b and
        # the persistent keyboard goal are expressed in the robot-root frame.
        root_rot_w = matrix_from_quat(quat_inv(root_pose_w[:, 3:7]))
        jacobian[:, :3, :] = torch.bmm(root_rot_w, jacobian[:, :3, :])
        jacobian[:, 3:, :] = torch.bmm(root_rot_w, jacobian[:, 3:, :])
        joint_pos = self.robot.data.joint_pos[:, arm.joint_ids]
        # Initialize from the measured wrist pose once. Afterwards, apply every
        # new delta to the previous goal rather than to a lagging measured pose.
        # With no keyboard input the absolute goal remains unchanged.
        if arm.target_pos is None or arm.target_quat is None:
            arm.target_pos = ee_pos_b.clone()
            arm.target_quat = ee_quat_b.clone()
        has_command = bool(torch.any(delta_pose != 0.0).item())
        if has_command:
            arm.target_pos, arm.target_quat = apply_delta_pose(arm.target_pos, arm.target_quat, delta_pose)
            lead = arm.target_pos - ee_pos_b
            lead_norm = torch.linalg.norm(lead, dim=-1, keepdim=True).clamp_min(1e-6)
            arm.target_pos = ee_pos_b + lead * torch.clamp(self.max_goal_lead / lead_norm, max=1.0)
        command = torch.cat((arm.target_pos, arm.target_quat), dim=-1)
        arm.controller.set_command(command)
        ik_joint_pos = arm.controller.compute(ee_pos_b, ee_quat_b, jacobian, joint_pos)
        joint_step = (self.step_gain * (ik_joint_pos - joint_pos)).clamp(-self.max_joint_step, self.max_joint_step)
        return joint_pos + joint_step
