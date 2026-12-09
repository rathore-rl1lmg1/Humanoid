"""Configuration for keyboard-driven differential IK teleoperation."""

from dataclasses import dataclass, field


@dataclass
class HumanoidKeyboardCfg:
    """Rates and Cartesian key bindings for the humanoid upper body."""

    position_speed: float = 0.25
    rotation_speed: float = 1.0
    torso_speed: float = 0.5
    print_help: bool = True

    # Values are Cartesian axes: x, y, z, roll, pitch, yaw.
    left_bindings: dict[str, tuple[int, float]] = field(
        default_factory=lambda: {
            "W": (0, 1.0),
            "S": (0, -1.0),
            "A": (1, 1.0),
            "D": (1, -1.0),
            "R": (2, 1.0),
            "F": (2, -1.0),
            "Q": (3, 1.0),
            "E": (3, -1.0),
            "Z": (4, 1.0),
            "X": (4, -1.0),
            "C": (5, 1.0),
            "V": (5, -1.0),
        }
    )
    right_bindings: dict[str, tuple[int, float]] = field(
        default_factory=lambda: {
            "I": (0, 1.0),
            "K": (0, -1.0),
            "J": (1, 1.0),
            "L": (1, -1.0),
            "U": (2, 1.0),
            "O": (2, -1.0),
            "Y": (3, 1.0),
            "H": (3, -1.0),
            "N": (4, 1.0),
            "M": (4, -1.0),
            "COMMA": (5, 1.0),
            "PERIOD": (5, -1.0),
        }
    )
    torso_bindings: dict[str, tuple[str, float]] = field(
        default_factory=lambda: {
            "RIGHT": ("waist_yaw_joint", 1.0),
            "LEFT": ("waist_yaw_joint", -1.0),
            "UP": ("waist_pitch_joint", 1.0),
            "DOWN": ("waist_pitch_joint", -1.0),
            "RIGHT_BRACKET": ("waist_roll_joint", 1.0),
            "LEFT_BRACKET": ("waist_roll_joint", -1.0),
        }
    )
