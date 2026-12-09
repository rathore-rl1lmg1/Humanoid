"""Keyboard device producing bimanual Cartesian differential-IK commands."""

from __future__ import annotations

import weakref
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

import carb
import omni

from ..config.keyboard_cfg import HumanoidKeyboardCfg


@dataclass
class HumanoidKeyboardCommand:
    """One simulation step of keyboard commands."""

    left_delta_pose: np.ndarray
    right_delta_pose: np.ndarray
    torso_delta: dict[str, float]


class KeyboardTeleop:
    """Track held keys and produce time-scaled Cartesian commands."""

    def __init__(self, cfg: HumanoidKeyboardCfg | None = None):
        self.cfg = cfg or HumanoidKeyboardCfg()
        self._pressed_keys: set[str] = set()
        self._reset_callbacks: list[Callable[[], None]] = []

        app_window = omni.appwindow.get_default_app_window()
        if app_window is None:
            raise RuntimeError("No Omniverse app window is available for keyboard input.")
        self._keyboard = app_window.get_keyboard()
        self._input = carb.input.acquire_input_interface()
        self._keyboard_sub = self._input.subscribe_to_keyboard_events(
            self._keyboard,
            lambda event, *args, obj=weakref.proxy(self): obj._on_keyboard_event(event, *args),
        )
        if self.cfg.print_help:
            print(self)

    def __del__(self):
        input_interface = getattr(self, "_input", None)
        subscription = getattr(self, "_keyboard_sub", None)
        if input_interface is not None and subscription is not None:
            input_interface.unsubscribe_to_keyboard_events(self._keyboard, subscription)
            self._keyboard_sub = None

    def __str__(self) -> str:
        return (
            "\nHumanoid Cartesian keyboard teleoperation (differential IK)\n"
            "  Left wrist position: W/S=x, A/D=y, R/F=z\n"
            "  Left wrist rotation: Q/E=roll, Z/X=pitch, C/V=yaw\n"
            "  Right wrist position: I/K=x, J/L=y, U/O=z\n"
            "  Right wrist rotation: Y/H=roll, N/M=pitch, ,/.=yaw\n"
            "  Torso: Left/Right=yaw, Up/Down=pitch, [/]=roll\n"
            "  Reset pose: Space\n"
        )

    def add_reset_callback(self, callback: Callable[[], None]) -> None:
        self._reset_callbacks.append(callback)

    def reset(self) -> None:
        self._pressed_keys.clear()

    def advance(self, dt: float) -> HumanoidKeyboardCommand:
        """Build relative wrist poses and torso joint increments for one step."""
        left_delta = self._cartesian_delta(self.cfg.left_bindings, dt)
        right_delta = self._cartesian_delta(self.cfg.right_bindings, dt)
        torso_delta: dict[str, float] = {}
        for key, (joint_name, direction) in self.cfg.torso_bindings.items():
            if key in self._pressed_keys:
                torso_delta[joint_name] = torso_delta.get(joint_name, 0.0) + direction * self.cfg.torso_speed * dt
        return HumanoidKeyboardCommand(left_delta, right_delta, torso_delta)

    def _cartesian_delta(self, bindings: dict[str, tuple[int, float]], dt: float) -> np.ndarray:
        delta = np.zeros(6, dtype=np.float32)
        for key, (axis, direction) in bindings.items():
            if key in self._pressed_keys:
                speed = self.cfg.position_speed if axis < 3 else self.cfg.rotation_speed
                delta[axis] += direction * speed * dt
        return delta

    def _on_keyboard_event(self, event, *args) -> bool:
        # CHAR events carry a plain string instead of a key, so only handle press/release.
        if event.type not in (carb.input.KeyboardEventType.KEY_PRESS, carb.input.KeyboardEventType.KEY_RELEASE):
            return True
        key = event.input.name
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            self._pressed_keys.add(key)
            if key == "SPACE":
                for callback in self._reset_callbacks:
                    callback()
        elif event.type == carb.input.KeyboardEventType.KEY_RELEASE:
            self._pressed_keys.discard(key)
        return True
