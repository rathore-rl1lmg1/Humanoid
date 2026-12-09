"""Configuration for direct, keyboard-driven upper-body joint control."""

from dataclasses import dataclass, field


@dataclass
class HumanoidEachJointKeyboardCfg:
    """Joint rates and positive/negative key pairs."""

    arm_speed: float = 0.8
    torso_speed: float = 0.5
    print_help: bool = True
    bindings: dict[str, tuple[str, str]] = field(
        default_factory=lambda: {
            "waist_yaw_joint": ("RIGHT", "LEFT"),
            "waist_pitch_joint": ("UP", "DOWN"),
            "waist_roll_joint": ("PAGE_UP", "PAGE_DOWN"),
            "left_shoulder_pitch_joint": ("W", "S"),
            "left_shoulder_roll_joint": ("A", "D"),
            "left_shoulder_yaw_joint": ("Q", "E"),
            "left_elbow_joint": ("R", "F"),
            "left_wrist_roll_joint": ("Z", "X"),
            "left_wrist_pitch_joint": ("C", "V"),
            "left_wrist_yaw_joint": ("T", "G"),
            "right_shoulder_pitch_joint": ("I", "K"),
            "right_shoulder_roll_joint": ("J", "L"),
            "right_shoulder_yaw_joint": ("U", "O"),
            "right_elbow_joint": ("P", "SEMICOLON"),
            "right_wrist_roll_joint": ("N", "M"),
            "right_wrist_pitch_joint": ("COMMA", "PERIOD"),
            "right_wrist_yaw_joint": ("RIGHT_BRACKET", "LEFT_BRACKET"),
        }
    )
