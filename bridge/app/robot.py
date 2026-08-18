from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Callable

logger = logging.getLogger(__name__)


@dataclass(slots=True)
class RobotState:
    q: list[float]
    tcp_pose: list[float]
    protective_stop: bool
    program_running: bool
    robot_mode: int


class URRobot:
    """Serialized ur_rtde wrapper for the simulated robot."""

    def __init__(self, host: str, emit: Callable[[str], None], auto_prepare: bool = False) -> None:
        self.host = host
        self.emit = emit
        self.auto_prepare = auto_prepare
        self.receive = None
        self.control = None
        self.dashboard = None
        self.connected = False
        self._lock = threading.Lock()
        self._last_control_attempt = 0.0
        self._remote_warning_sent = False
        self._force_input_enabled = False
        self._control_needs_reconnect = False

    def _connect_dashboard(self) -> None:
        if self.dashboard is not None:
            return
        import dashboard_client

        dashboard = dashboard_client.DashboardClient(self.host)
        dashboard.connect()
        self.dashboard = dashboard

    def _prepare_simulator(self) -> None:
        """Power and release brakes only when explicitly enabled for the URSim service."""
        if not self.auto_prepare or self.host not in {"ursim", "127.0.0.1", "localhost"}:
            return
        self._connect_dashboard()
        dashboard = self.dashboard
        if dashboard is None:
            return
        mode = dashboard.robotmode()
        self.emit(f"URSim dashboard · {mode}")
        if "POWER_OFF" in mode:
            dashboard.powerOn()
            self.emit("URSim power on requested")
            time.sleep(2.0)
            mode = dashboard.robotmode()
        if "IDLE" in mode or "POWER_ON" in mode:
            dashboard.brakeRelease()
            self.emit("URSim brake release requested")
            time.sleep(2.0)

    def connect(self) -> bool:
        if self.connected:
            return True
        try:
            import rtde_control
            import rtde_receive

            self.emit(f"Connecting to UR controller at {self.host}:30004")
            self.receive = rtde_receive.RTDEReceiveInterface(self.host, 500.0)
            self.connected = bool(self.receive.isConnected())
            if self.connected:
                self.emit("ur_rtde receive connected · actual_q streaming at 500 Hz")
                try:
                    self._connect_dashboard()
                except Exception as exc:
                    logger.info("Dashboard not ready yet: %s", exc)
            return self.connected
        except Exception as exc:  # URSim may still be booting.
            logger.warning("UR connection failed: %s", exc)
            self.disconnect()
            return False

    def disconnect(self) -> None:
        with self._lock:
            for interface in (self.control, self.receive, self.dashboard):
                try:
                    if interface is not None:
                        interface.disconnect()
                except Exception:
                    pass
            self.receive = None
            self.control = None
            self.dashboard = None
            self.connected = False
            self._force_input_enabled = False
            self._control_needs_reconnect = False

    def _ensure_control(self) -> bool:
        if self._control_needs_reconnect and self.control is not None:
            try:
                self.control.disconnect()
            except Exception:
                pass
            self.control = None
        if self.control is not None:
            try:
                if self.control.isConnected() and self.control.isProgramRunning():
                    return True
            except Exception:
                pass
            try:
                self.control.disconnect()
            except Exception:
                pass
            self.control = None
        now = time.monotonic()
        if now - self._last_control_attempt < 1.0:
            return False
        self._last_control_attempt = now
        try:
            self._connect_dashboard()
            if self.dashboard is not None and not self.dashboard.isInRemoteControl():
                if not self._remote_warning_sent:
                    self.emit("Switch URSim to Remote Control, then press Start again")
                    self._remote_warning_sent = True
                return False
            self._remote_warning_sent = False
            self._prepare_simulator()
            import rtde_control

            self.control = rtde_control.RTDEControlInterface(self.host)
            if self.control.isConnected():
                self._control_needs_reconnect = False
                self.emit("ur_rtde control connected · servoJ enabled")
                return True
        except Exception as exc:
            logger.warning("RTDE control connection failed: %s", exc)
            self.control = None
        return False

    def read(self) -> RobotState | None:
        if not self.connected or self.receive is None:
            return None
        try:
            q = list(self.receive.getActualQ())
            safety_bits = int(self.receive.getSafetyStatusBits())
            robot_bits = int(self.receive.getRobotStatus())
            protective_stop = bool(safety_bits & (1 << 2))
            if protective_stop:
                self._control_needs_reconnect = True
            return RobotState(
                q=q,
                tcp_pose=list(self.receive.getActualTCPPose()),
                protective_stop=protective_stop,
                program_running=bool(robot_bits & (1 << 1)),
                robot_mode=int(self.receive.getRobotMode()),
            )
        except Exception as exc:
            logger.warning("RTDE read failed: %s", exc)
            self.disconnect()
            return None

    def servo_j(self, target_q: list[float], period: float) -> bool:
        if not self.connected or not self._ensure_control() or self.control is None:
            return False
        try:
            return bool(self.control.servoJ(target_q, 0.0, 0.0, period, 0.10, 300.0))
        except Exception as exc:
            logger.warning("servoJ failed: %s", exc)
            return False

    def servo_stop(self) -> None:
        if not self.connected or self.control is None:
            return
        with self._lock:
            try:
                self.control.servoStop(1.0)
            except Exception as exc:
                logger.warning("servoStop failed: %s", exc)

    def move_j_async(self, target_q: list[float]) -> bool:
        if not self.connected or not self._ensure_control() or self.control is None:
            return False
        try:
            return bool(self.control.moveJ(target_q, 0.55, 0.55, True))
        except Exception as exc:
            logger.warning("moveJ failed: %s", exc)
            return False

    def move_l_async(self, target_pose: list[float]) -> bool:
        if not self.connected or not self._ensure_control() or self.control is None:
            return False
        try:
            moved = bool(self.control.moveL(target_pose, 0.12, 0.35, True))
            if not moved:
                self._control_needs_reconnect = True
            return moved
        except Exception as exc:
            logger.warning("moveL failed: %s", exc)
            self._control_needs_reconnect = True
            return False

    def linear_stop(self) -> None:
        """Stop an asynchronous moveL without terminating the RTDE script."""
        if not self.connected or self.control is None:
            return
        try:
            self.control.stopL(1.0, False)
        except Exception as exc:
            logger.warning("stopL failed: %s", exc)
            self._control_needs_reconnect = True

    def _enable_force_input(self) -> bool:
        if self._force_input_enabled:
            return True
        if not self.connected or not self._ensure_control() or self.control is None:
            return False
        try:
            # Prime the register immediately before enabling the controller's
            # external F/T watchdog, then keep refreshing it every force tick.
            self.control.setExternalForceTorque([0.0] * 6)
            enabled = bool(self.control.ftRtdeInputEnable(True))
            self.control.setExternalForceTorque([0.0] * 6)
            self.control.forceModeSetDamping(0.18)
            self.control.forceModeSetGainScaling(0.7)
            self._force_input_enabled = enabled
            if enabled:
                self.emit("External F/T input enabled · MuJoCo wrench feeding URControl")
            return enabled
        except Exception as exc:
            logger.warning("External F/T enable failed: %s", exc)
            return False

    def force_step(
        self,
        selection: list[int],
        requested_wrench: list[float],
        measured_wrench: list[float],
        limits: list[float],
        use_external_force: bool = False,
    ) -> bool:
        if not self.connected or not self._ensure_control() or self.control is None:
            return False
        try:
            if use_external_force:
                if not self._enable_force_input():
                    return False
                self.control.setExternalForceTorque(measured_wrench)
            return bool(
                self.control.forceMode(
                    [0.0] * 6,
                    selection,
                    requested_wrench,
                    2,
                    limits,
                )
            )
        except Exception as exc:
            logger.warning("forceMode failed: %s", exc)
            return False

    def force_stop(self) -> None:
        if self.control is None:
            self._force_input_enabled = False
            return
        with self._lock:
            try:
                self.control.forceModeStop()
            except Exception as exc:
                logger.warning("forceModeStop failed: %s", exc)
            try:
                self.control.ftRtdeInputEnable(False)
            except Exception as exc:
                logger.warning("External F/T disable failed: %s", exc)
            self._force_input_enabled = False

    def trigger_protective_stop(self) -> bool:
        if not self.connected or not self._ensure_control() or self.control is None:
            return False
        try:
            stopped = bool(self.control.triggerProtectiveStop())
            if stopped:
                # URControl terminates the uploaded RTDE script on a p-stop
                # while the socket can still report connected. The next motion
                # must create a fresh interface and upload a new script.
                self._control_needs_reconnect = True
            return stopped
        except Exception as exc:
            logger.warning("triggerProtectiveStop failed: %s", exc)
            return False
