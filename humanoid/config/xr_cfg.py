"""ALVR/OpenXR configuration for Meta Quest 2 humanoid hand tracking."""

from isaaclab.devices.device_base import DeviceBase
from isaaclab.devices.openxr import OpenXRDeviceCfg, XrCfg
from isaaclab.devices.openxr.retargeters import Se3AbsRetargeterCfg

# The static anchor matches Isaac Lab's fixed-base G1 XR setup. Adjust anchor_pos
# if the robot appears too high, low, near, or far away inside the Quest view.
QUEST2_ALVR_XR_CFG = XrCfg(
    anchor_pos=(0.0, 0.0, -0.45),
    anchor_rot=(1.0, 0.0, 0.0, 0.0),
    anchor_prim_path=None,
    near_plane=0.10,
    fixed_anchor_height=True,
)


def make_quest2_handtracking_cfg(sim_device: str) -> OpenXRDeviceCfg:
    """Create two-wrist hand-tracking retargeters for ALVR/OpenXR."""
    return OpenXRDeviceCfg(
        teleoperation_active_default=True,
        sim_device=sim_device,
        xr_cfg=QUEST2_ALVR_XR_CFG,
        retargeters=[
            Se3AbsRetargeterCfg(
                bound_hand=DeviceBase.TrackingTarget.HAND_LEFT,
                use_wrist_position=True,
                use_wrist_rotation=True,
                zero_out_xy_rotation=False,
                enable_visualization=False,
                sim_device=sim_device,
            ),
            Se3AbsRetargeterCfg(
                bound_hand=DeviceBase.TrackingTarget.HAND_RIGHT,
                use_wrist_position=True,
                use_wrist_rotation=True,
                zero_out_xy_rotation=False,
                enable_visualization=False,
                sim_device=sim_device,
            ),
        ],
    )
