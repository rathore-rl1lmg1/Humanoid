"""Keyboard device for direct torso and individual arm-joint control."""

from __future__ import annotations

import weakref
from collections.abc import Callable, Sequence

import numpy as np

import carb
import omni

from ..config.keyboard_cfg_each_joint import HumanoidEachJointKeyboardCfg


class EachJointKeyboardTeleop:
    """Convert held keys into joint-position increments."""

    def __init__(self, joint_names: Sequence[str], cfg: HumanoidEachJointKeyboardCfg | None = None):
        self.cfg = cfg or HumanoidEachJointKeyboardCfg()
        self.joint_names = list(joint_names)
        self._joint_index = {name: index for index, name in enumerate(self.joint_names)}
        self._pressed_keys: set[str] = set()
        self._reset_callbacks: list[Callable[[], None]] = []

        missing = sorted(set(self.cfg.bindings).difference(self._joint_index))
        if missing:
            carb.log_warn(f"Each-joint keyboard bindings ignored for missing joints: {missing}")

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
            "\nHumanoid each-joint keyboard teleoperation\n"
            "  Torso: Left/Right=yaw, Up/Down=pitch, PgUp/PgDn=roll\n"
            "  Left: W/S=shoulder pitch, A/D=roll, Q/E=yaw, R/F=elbow,\n"
            "        Z/X=wrist roll, C/V=pitch, T/G=yaw\n"
            "  Right: I/K=shoulder pitch, J/L=roll, U/O=yaw, P/;=elbow,\n"
            "         N/M=wrist roll, ,/.=pitch, ]/[=yaw\n"
            "  Reset pose: Space\n"
        )

    def add_reset_callback(self, callback: Callable[[], None]) -> None:
        self._reset_callbacks.append(callback)

    def reset(self) -> None:
        self._pressed_keys.clear()

    def advance(self, dt: float) -> np.ndarray:
        delta = np.zeros(len(self.joint_names), dtype=np.float32)
        for joint_name, (positive_key, negative_key) in self.cfg.bindings.items():
            joint_id = self._joint_index.get(joint_name)
            if joint_id is None:
                continue
            direction = float(positive_key in self._pressed_keys) - float(negative_key in self._pressed_keys)
            speed = self.cfg.torso_speed if joint_name.startswith("waist_") else self.cfg.arm_speed
            delta[joint_id] = direction * speed * dt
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
