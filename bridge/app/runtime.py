from __future__ import annotations

import copy
import logging
import os
import queue
import threading
import time
from dataclasses import asdict, dataclass, field

import numpy as np

from .joint_dynamics import from_environment
from .physics import BOX_START, UR20Twin
from .robot import RobotState, URRobot

logger = logging.getLogger(__name__)

# The corrected staging pose places the flange at about 0.413 m. Keeping Home
# at 0.410 m provides real clearance above the 0.160 m box plus the 0.140 m J6
# collision cylinder. Home always takes max(HOME_Z, current_z), so it can never
# command a downward move.
HOME_Z = 0.41


@dataclass(slots=True)
class Config:
    request: str | None = None


@dataclass(slots=True)
class Telemetry:
    q: list[float] = field(default_factory=lambda: [-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])
    loopHz: float = 0.0
    programRunning: bool = False
    urConnected: bool = False
    protectiveStop: bool = False
    robotMode: int = 0
    mujocoTrackingError: float = 0.0
    motionCommanded: bool = False
    timestamp: float = 0.0
    experiment: str = "idle"
    stopCause: str = ""
    boxPosition: list[float] = field(default_factory=lambda: list(BOX_START))
    boxQuaternion: list[float] = field(default_factory=lambda: [1.0, 0.0, 0.0, 0.0])
    tcpPosition: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    wrench: list[float] = field(default_factory=lambda: [0.0] * 6)
    contactForce: float = 0.0
    robotGroundForce: float = 0.0
    externalFTActive: bool = False
    dynamicsCouplingActive: bool = False
    dynamicsHookStatus: int = 0


def _rotation_from_vector(rotation_vector: list[float]) -> np.ndarray:
    vector = np.asarray(rotation_vector, dtype=float)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-10:
        return np.eye(3)
    axis = vector / angle
    skew = np.array(
        [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]]
    )
    return np.eye(3) + np.sin(angle) * skew + (1.0 - np.cos(angle)) * (skew @ skew)


def _wrench_in_tcp(robot_state: RobotState, wrench_world: list[float]) -> list[float]:
    rotation = _rotation_from_vector(robot_state.tcp_pose[3:6])
    wrench = np.asarray(wrench_world, dtype=float)
    return np.concatenate((rotation.T @ wrench[:3], rotation.T @ wrench[3:])).tolist()


class Runtime:
    def __init__(self) -> None:
        self.loop_hz = float(os.environ.get("LOOP_HZ", "500"))
        self.config = Config()
        self.telemetry = Telemetry()
        self.events: queue.SimpleQueue[str] = queue.SimpleQueue()
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._robot = URRobot(
            os.environ.get("UR_HOST", "ursim"),
            self.emit,
            auto_prepare=os.environ.get("AUTO_PREPARE_URSIM", "false").lower() == "true",
        )
        self._dynamics = from_environment()

    def emit(self, message: str) -> None:
        logger.info(message)
        self.events.put(message)

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="sync-loop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3)
        self._robot.force_stop()
        # Do this while the dedicated RTDE socket is still delivering packets;
        # otherwise URControl correctly reports C207 when the process exits.
        self._robot.disable_external_force_input()
        self._robot.servo_stop()
        self._robot.stop_control_script()
        self._robot.disconnect()
        self._dynamics.close()

    def snapshot(self) -> dict:
        with self._lock:
            return asdict(copy.deepcopy(self.telemetry))

    def next_event(self) -> str | None:
        try:
            return self.events.get_nowait()
        except queue.Empty:
            return None

    def command(self, message: dict) -> None:
        kind = message.get("type")
        if kind not in {"home", "slide", "press", "stop", "reset"}:
            return
        with self._lock:
            self.config.request = kind

    def _run(self) -> None:
        try:
            self.emit("Loading the official UR20 description and contact scene into MuJoCo")
            twin = UR20Twin()
            self.emit("MuJoCo ground and dynamic box ready · 2 ms physics loop")
        except Exception as exc:
            logger.exception("MuJoCo initialization failed")
            self.emit(f"MuJoCo initialization failed · {exc}")
            return

        period = 1.0 / self.loop_hz
        started = time.perf_counter()
        last_connect_attempt = 0.0
        last_tick = time.perf_counter()
        deadline = last_tick
        filtered_hz = self.loop_hz
        experiment = "idle"
        stop_cause = ""
        home_target_z = HOME_Z
        pending_home = False
        force_command_started = False

        while not self._stop.is_set():
            tick = time.perf_counter()
            timestamp = tick - started
            with self._lock:
                request = self.config.request
                self.config.request = None

            if not self._robot.connected and tick - last_connect_attempt >= 2.0:
                last_connect_attempt = tick
                self._robot.connect()

            robot_state = self._robot.read()
            q = robot_state.q if robot_state else self.telemetry.q
            physics = twin.sync(q)
            contact_torque = twin.joint_torques_for_wrench(physics.wrench_world)
            self._dynamics.publish(
                np.asarray(physics.wrench_world, dtype=float), contact_torque, period
            )
            dynamics_active, dynamics_status = self._dynamics.status()
            measured_wrench = (
                _wrench_in_tcp(robot_state, physics.wrench_world) if robot_state else [0.0] * 6
            )
            external_ft_active = False
            if robot_state and not robot_state.protective_stop:
                external_ft_active = self._robot.set_external_wrench(measured_wrench)

            if request == "home":
                if robot_state and robot_state.protective_stop:
                    pending_home = True
                    self.emit("Home queued · unlock the URSim protective stop")
                elif robot_state and robot_state.tcp_pose[2] >= HOME_Z - 0.005:
                    pending_home = False
                    experiment = "home"
                    stop_cause = ""
                    self.emit("Already at Home")
                elif experiment == "homing" and robot_state and robot_state.program_running:
                    self.emit("Home already moving")
                else:
                    # An interrupted moveL is retried through move_l_async,
                    # which reconnects if URControl killed the RTDE script.
                    pending_home = True
            elif request == "press" and robot_state and not robot_state.protective_stop:
                pending_home = False
                if experiment == "press":
                    self.emit("Press already moving")
                else:
                    if experiment == "homing":
                        self._robot.linear_stop()
                    elif experiment == "slide":
                        self._robot.force_stop()
                    experiment = "press"
                    force_command_started = False
                    stop_cause = ""
                    self.emit("Press · force mode straight down")
            elif request == "slide" and robot_state and not robot_state.protective_stop:
                pending_home = False
                if experiment == "slide":
                    self.emit("Slide already moving")
                else:
                    if experiment == "homing":
                        self._robot.linear_stop()
                    elif experiment == "press":
                        self._robot.force_stop()
                    experiment = "slide"
                    force_command_started = False
                    stop_cause = ""
                    self.emit("Slide · force mode along ground X")
            elif request == "stop":
                pending_home = False
                if experiment == "homing":
                    self._robot.linear_stop()
                elif experiment in {"slide", "press"}:
                    self._robot.force_stop()
                force_command_started = False
                experiment = "idle"
                self.emit("Contact experiment stopped")
            elif request == "reset":
                twin.reset_box()
                self.emit("MuJoCo box reset")

            protective_stop = robot_state.protective_stop if robot_state else False
            if protective_stop and experiment != "protective_stop":
                force_command_started = False
                experiment = "protective_stop"
                stop_cause = stop_cause or "URControl safety system"
                self.emit(f"URControl protective stop · {stop_cause}")

            if pending_home and robot_state and not protective_stop:
                if experiment in {"slide", "press"}:
                    self._robot.force_stop()
                force_command_started = False
                home_target_z = max(HOME_Z, float(robot_state.tcp_pose[2]))
                target_pose = list(robot_state.tcp_pose)
                target_pose[2] = home_target_z
                if self._robot.move_l_async(target_pose):
                    pending_home = False
                    experiment = "homing"
                    stop_cause = ""
                    self.emit(f"Home · moving straight up to Z {home_target_z:.3f} m")

            if robot_state and not protective_stop:
                if experiment == "homing" and abs(robot_state.tcp_pose[2] - home_target_z) < 0.005:
                    experiment = "home"
                    self.emit("Home reached")

                # A force-mode envelope error terminates the uploaded RTDE
                # program. Never turn that into a reconnect/re-upload loop:
                # repeated program starts can themselves trip URControl's
                # position/velocity sanity checks. Latch the experiment off
                # and wait for an explicit Home/Press/Slide command.
                if (
                    experiment in {"slide", "press"}
                    and force_command_started
                    and not robot_state.program_running
                ):
                    self._robot.force_stop()
                    force_command_started = False
                    experiment = "force_mode_stopped"
                    stop_cause = "URControl force_mode program stopped"
                    self.emit(
                        "Force mode stopped by URControl · command latched off (no automatic retry)"
                    )

                if experiment == "slide":
                    already_started = force_command_started
                    active = self._robot.force_step(
                        [1, 0, 0, 0, 0, 0],
                        [-25.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        [0.08, 0.035, 0.035, 0.20, 0.20, 0.20],
                        allow_reconnect=not already_started,
                    )
                    if already_started and not active:
                        self._robot.force_stop()
                        force_command_started = False
                        experiment = "force_mode_stopped"
                        stop_cause = "URControl force_mode program stopped"
                        self.emit(
                            "Force mode stopped by URControl · command latched off (no automatic retry)"
                        )
                    else:
                        force_command_started = force_command_started or active
                    if active and physics.box_position[0] > 1.15:
                        self._robot.force_stop()
                        force_command_started = False
                        experiment = "complete"
                        self.emit("Slide complete · box moved 300 mm without a stop")
                elif experiment == "press":
                    already_started = force_command_started
                    active = self._robot.force_step(
                        [0, 0, 1, 0, 0, 0],
                        [0.0, 0.0, -300.0, 0.0, 0.0, 0.0],
                        [0.02, 0.02, 0.035, 0.15, 0.15, 0.15],
                        allow_reconnect=not already_started,
                    )
                    if already_started and not active:
                        self._robot.force_stop()
                        force_command_started = False
                        experiment = "force_mode_stopped"
                        stop_cause = "URControl force_mode program stopped"
                        self.emit(
                            "Force mode stopped by URControl · command latched off (no automatic retry)"
                        )
                    else:
                        force_command_started = force_command_started or active

            elapsed = max(tick - last_tick, 1e-6)
            filtered_hz = filtered_hz * 0.9 + (1.0 / elapsed) * 0.1
            last_tick = tick

            with self._lock:
                self.telemetry = Telemetry(
                    q=q,
                    loopHz=min(filtered_hz, self.loop_hz * 1.2),
                    programRunning=robot_state.program_running if robot_state else False,
                    urConnected=self._robot.connected,
                    protectiveStop=protective_stop,
                    robotMode=robot_state.robot_mode if robot_state else 0,
                    mujocoTrackingError=physics.tracking_error,
                    motionCommanded=experiment in {"homing", "slide", "press", "stop_requested"},
                    timestamp=timestamp,
                    experiment=experiment,
                    stopCause=stop_cause,
                    boxPosition=physics.box_position,
                    boxQuaternion=physics.box_quaternion,
                    tcpPosition=physics.tcp_position,
                    wrench=physics.wrench_world,
                    contactForce=physics.contact_force,
                    robotGroundForce=physics.robot_ground_force,
                    externalFTActive=external_ft_active,
                    dynamicsCouplingActive=dynamics_active,
                    dynamicsHookStatus=dynamics_status,
                )

            deadline += period
            remaining = deadline - time.perf_counter()
            spin_margin = min(0.0011, period * 0.55)
            if remaining > spin_margin:
                self._stop.wait(remaining - spin_margin)
            while not self._stop.is_set() and time.perf_counter() < deadline:
                pass
            if time.perf_counter() - deadline > period:
                deadline = time.perf_counter()
