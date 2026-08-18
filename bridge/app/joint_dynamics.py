from __future__ import annotations

import mmap
import os
from pathlib import Path
import struct
import time

import numpy as np


MAGIC = 0x55524343
VERSION = 1
FLAG_ARMED = 0x1
FLAG_CONTACT = 0x2
HEADER = struct.Struct("<IIIIQII")
PAYLOAD = struct.Struct("<30d")
STATE_SIZE = 4096

# A deliberately damped, low-order joint compliance model. The values are
# experiment parameters, not UR safety thresholds; URControl remains the only
# component that decides whether its native safety state changes.
STIFFNESS = np.array([2800.0, 2800.0, 2100.0, 700.0, 420.0, 260.0])
INERTIA = np.array([9.0, 9.0, 6.0, 1.4, 0.8, 0.45])
DAMPING = 2.0 * 1.15 * np.sqrt(STIFFNESS * INERTIA)
POSITION_LIMIT = np.array([0.045, 0.045, 0.055, 0.075, 0.095, 0.11])
VELOCITY_LIMIT = np.array([0.35, 0.35, 0.45, 0.65, 0.8, 1.0])
TORQUE_PER_AMP = np.array([28.0, 28.0, 22.0, 10.0, 7.0, 5.0])
CURRENT_LIMIT = np.array([0.32, 0.32, 0.30, 0.24, 0.22, 0.20])


class JointDynamicsChannel:
    """Publish MuJoCo joint dynamics to the in-process URSim-only hook."""

    def __init__(self, enabled: bool, path: str) -> None:
        self.enabled = enabled
        self.path = Path(path)
        self._file = None
        self._mapping: mmap.mmap | None = None
        self._sequence = 0
        self._position = np.zeros(6, dtype=float)
        self._velocity = np.zeros(6, dtype=float)
        self._last_applied_cycles = 0
        self._last_applied_at = 0.0
        if enabled:
            self._open()

    def _open(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("a+b")
        self._file.truncate(STATE_SIZE)
        self._file.flush()
        self._mapping = mmap.mmap(self._file.fileno(), STATE_SIZE)
        self.publish(np.zeros(6), np.zeros(6), 0.002)

    def publish(self, wrench: np.ndarray, joint_torque: np.ndarray, dt: float) -> None:
        mapping = self._mapping
        if mapping is None:
            return
        wrench = np.asarray(wrench, dtype=float)
        joint_torque = np.asarray(joint_torque, dtype=float)
        safe_dt = float(np.clip(dt, 0.0005, 0.006))
        acceleration = (
            joint_torque - DAMPING * self._velocity - STIFFNESS * self._position
        ) / INERTIA
        self._velocity = np.clip(
            self._velocity + acceleration * safe_dt, -VELOCITY_LIMIT, VELOCITY_LIMIT
        )
        self._position = np.clip(
            self._position + self._velocity * safe_dt, -POSITION_LIMIT, POSITION_LIMIT
        )
        current = np.clip(joint_torque / TORQUE_PER_AMP, -CURRENT_LIMIT, CURRENT_LIMIT)
        contact = float(np.linalg.norm(wrench[:3])) > 1.0
        flags = FLAG_ARMED | (FLAG_CONTACT if contact else 0)

        self._sequence = (self._sequence + 2) & 0xFFFFFFFE
        odd_sequence = self._sequence | 1
        even_sequence = self._sequence
        struct.pack_into("<I", mapping, 8, odd_sequence)
        payload = np.concatenate(
            (self._position, self._velocity, current, joint_torque, wrench)
        )
        PAYLOAD.pack_into(mapping, HEADER.size, *payload.tolist())
        struct.pack_into("<Q", mapping, 16, time.monotonic_ns())
        struct.pack_into("<I", mapping, 12, flags)
        struct.pack_into("<II", mapping, 0, MAGIC, VERSION)
        struct.pack_into("<I", mapping, 8, even_sequence)

    def status(self) -> tuple[bool, int]:
        mapping = self._mapping
        if mapping is None:
            return False, 0
        _, _, _, _, _, applied_cycles, hook_status = HEADER.unpack_from(mapping, 0)
        now = time.monotonic()
        if applied_cycles != self._last_applied_cycles:
            self._last_applied_cycles = applied_cycles
            self._last_applied_at = now
        return now - self._last_applied_at < 0.1, hook_status

    def close(self) -> None:
        mapping = self._mapping
        if mapping is not None:
            self._position[:] = 0.0
            self._velocity[:] = 0.0
            self.publish(np.zeros(6), np.zeros(6), 0.002)
            struct.pack_into("<I", mapping, 12, 0)
            mapping.flush()
            mapping.close()
        self._mapping = None
        if self._file is not None:
            self._file.close()
        self._file = None


def from_environment() -> JointDynamicsChannel:
    enabled = os.environ.get("URCONTROL_DYNAMICS_COUPLING", "false").lower() == "true"
    path = os.environ.get("URCONTROL_DYNAMICS_PATH", "/contact-coupling/state.bin")
    return JointDynamicsChannel(enabled, path)
