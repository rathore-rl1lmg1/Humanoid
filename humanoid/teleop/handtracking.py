"""Quest 2 ALVR/OpenXR hand-tracking input for bimanual Pink IK."""

from __future__ import annotations

from collections.abc import Callable

import torch

from isaaclab.devices.teleop_device_factory import create_teleop_device

from ..config.xr_cfg import make_quest2_handtracking_cfg


class Quest2HandTracking:
    """Return left and right wrist poses as ``xyz + wxyz`` tensors."""

    def __init__(self, sim_device: str, reset_callback: Callable[[], None] | None = None):
        cfg = make_quest2_handtracking_cfg(sim_device)
        callbacks = {"RESET": reset_callback} if reset_callback is not None else None
        self._device = create_teleop_device("handtracking", {"handtracking": cfg}, callbacks)
        print(self._device)

    def reset(self) -> None:
        self._device.reset()

    def advance(self) -> tuple[torch.Tensor, torch.Tensor] | None:
        """Read wrist poses, rejecting OpenXR's untracked default poses."""
        command = self._device.advance()
        if not isinstance(command, torch.Tensor) or command.numel() < 14:
            return None
        left_pose = command[:7]
        right_pose = command[7:14]
        left_valid = torch.linalg.vector_norm(left_pose[:3]) > 0.05 and torch.linalg.vector_norm(left_pose[3:]) > 0.5
        right_valid = torch.linalg.vector_norm(right_pose[:3]) > 0.05 and torch.linalg.vector_norm(right_pose[3:]) > 0.5
        if not bool(left_valid.item() and right_valid.item()):
            return None
        return left_pose.unsqueeze(0), right_pose.unsqueeze(0)
