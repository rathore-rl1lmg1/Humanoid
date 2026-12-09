"""Whole-upper-body Pink IK controller for OpenXR wrist targets."""

from __future__ import annotations

import pinocchio as pin
import torch

import isaaclab.utils.math as math_utils
from isaaclab.controllers.pink_ik import NullSpacePostureTask, PinkIKController, PinkIKControllerCfg
from isaaclab.controllers.pink_ik.local_frame_task import LocalFrameTask
from isaaclab.scene import InteractiveScene

from ..humanoid_cfg import HUMANOID_CFG


class HumanoidPinkXRController:
    """Solve both wrist tasks together using waist and both arm chains."""

    def __init__(self, scene: InteractiveScene, urdf_path: str, mesh_path: str | None, device: str):
        self.robot = scene["robot"]
        self.scene = scene
        self.device = device
        self.controlled_joint_ids, controlled_joint_names = self.robot.find_joints(
            [
                "waist_yaw_joint",
                "waist_roll_joint",
                "waist_pitch_joint",
                ".*_shoulder_pitch_joint",
                ".*_shoulder_roll_joint",
                ".*_shoulder_yaw_joint",
                ".*_elbow_joint",
                ".*_wrist_roll_joint",
                ".*_wrist_pitch_joint",
                ".*_wrist_yaw_joint",
            ],
            preserve_order=False,
        )
        self.left_task = LocalFrameTask(
            "left_rubber_hand",
            base_link_frame_name="pelvis",
            position_cost=8.0,
            orientation_cost=2.0,
            lm_damping=10.0,
            gain=0.5,
        )
        self.right_task = LocalFrameTask(
            "right_rubber_hand",
            base_link_frame_name="pelvis",
            position_cost=8.0,
            orientation_cost=2.0,
            lm_damping=10.0,
            gain=0.5,
        )
        posture_task = NullSpacePostureTask(
            cost=0.5,
            lm_damping=1.0,
            controlled_frames=["left_rubber_hand", "right_rubber_hand"],
            controlled_joints=[
                "waist_yaw_joint",
                "waist_roll_joint",
                "waist_pitch_joint",
                "left_shoulder_pitch_joint",
                "left_shoulder_roll_joint",
                "left_shoulder_yaw_joint",
                "right_shoulder_pitch_joint",
                "right_shoulder_roll_joint",
                "right_shoulder_yaw_joint",
            ],
            gain=0.3,
        )
        cfg = PinkIKControllerCfg(
            urdf_path=urdf_path,
            mesh_path=mesh_path,
            articulation_name="robot",
            base_link_name="pelvis",
            num_hand_joints=0,
            show_ik_warnings=True,
            fail_on_joint_limit_violation=False,
            xr_enabled=True,
            joint_names=controlled_joint_names,
            all_joint_names=self.robot.joint_names,
            variable_input_tasks=[self.left_task, self.right_task, posture_task],
            fixed_input_tasks=[],
        )
        self.controller = PinkIKController(cfg, HUMANOID_CFG, device, self.controlled_joint_ids)
        self.pelvis_body_id = self.robot.body_names.index("pelvis")
        self.left_body_id = self.robot.body_names.index("left_rubber_hand")
        self.right_body_id = self.robot.body_names.index("right_rubber_hand")
        self._initialize_targets_from_robot()

    def reset(self) -> None:
        """Re-anchor both Pink goals to the robot's current wrist poses."""
        self._initialize_targets_from_robot()

    def set_world_targets(self, left_pose: torch.Tensor, right_pose: torch.Tensor) -> None:
        """Transform OpenXR world poses into the pelvis frame used by Pink."""
        pelvis_pose_w = self.robot.data.body_pose_w[:, self.pelvis_body_id].clone()
        pelvis_pose_w[:, :3] -= self.scene.env_origins
        pelvis_matrix = math_utils.make_pose(pelvis_pose_w[:, :3], math_utils.matrix_from_quat(pelvis_pose_w[:, 3:]))
        pelvis_inverse = math_utils.pose_inv(pelvis_matrix)
        self._set_task_from_world(self.left_task, left_pose, pelvis_inverse)
        self._set_task_from_world(self.right_task, right_pose, pelvis_inverse)

    def current_wrist_world_poses(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Return wrist poses in the environment-relative world frame."""
        left_pose = self.robot.data.body_pose_w[:, self.left_body_id].clone()
        right_pose = self.robot.data.body_pose_w[:, self.right_body_id].clone()
        left_pose[:, :3] -= self.scene.env_origins
        right_pose[:, :3] -= self.scene.env_origins
        return left_pose, right_pose

    def compute(self, dt: float) -> torch.Tensor:
        """Return controlled joint position targets for the current Pink goals."""
        current = self.robot.data.joint_pos[0].detach().cpu().numpy()
        return self.controller.compute(current, dt).unsqueeze(0)

    def _initialize_targets_from_robot(self) -> None:
        pelvis_pose_w = self.robot.data.body_pose_w[:, self.pelvis_body_id].clone()
        pelvis_pose_w[:, :3] -= self.scene.env_origins
        pelvis_inverse = math_utils.pose_inv(
            math_utils.make_pose(pelvis_pose_w[:, :3], math_utils.matrix_from_quat(pelvis_pose_w[:, 3:]))
        )
        left_pose, right_pose = self.current_wrist_world_poses()
        self._set_task_from_world(self.left_task, left_pose, pelvis_inverse)
        self._set_task_from_world(self.right_task, right_pose, pelvis_inverse)

    @staticmethod
    def _set_task_from_world(task: LocalFrameTask, pose_w: torch.Tensor, pelvis_inverse: torch.Tensor) -> None:
        target_w = math_utils.make_pose(pose_w[:, :3], math_utils.matrix_from_quat(pose_w[:, 3:]))
        target_b = math_utils.pose_in_A_to_pose_in_B(target_w, pelvis_inverse)
        position, rotation = math_utils.unmake_pose(target_b)
        task.set_target(pin.SE3(rotation[0].detach().cpu().numpy(), position[0].detach().cpu().numpy()))
