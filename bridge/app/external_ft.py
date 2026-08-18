from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable

logger = logging.getLogger(__name__)


class ExternalFTStream:
    """Own and refresh URControl's external_force_torque RTDE input.

    The official UR RTDE client is intentionally used on a dedicated socket.
    Its output recipe provides the controller's 500 Hz cadence; each received
    timestamp is followed by one update of the external F/T input recipe.
    """

    def __init__(self, host: str, emit: Callable[[str], None], frequency: float = 500.0) -> None:
        self.host = host
        self.emit = emit
        self.frequency = frequency
        self._wrench = [0.0] * 6
        self._wrench_updated_at = 0.0
        self._wrench_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread: threading.Thread | None = None
        self._connection = None
        self._healthy = False
        self._last_start_attempt = 0.0
        self._error = ""

    @property
    def healthy(self) -> bool:
        with self._state_lock:
            return self._healthy

    @property
    def error(self) -> str:
        with self._state_lock:
            return self._error

    def set_wrench(self, wrench: list[float]) -> None:
        if len(wrench) != 6:
            raise ValueError("external F/T wrench must contain six values")
        with self._wrench_lock:
            self._wrench = [float(value) for value in wrench]
            self._wrench_updated_at = time.monotonic()

    def start(self) -> bool:
        if self.healthy:
            return True
        thread = self._thread
        if thread is not None and thread.is_alive():
            return self._ready.wait(timeout=0.25) and self.healthy
        now = time.monotonic()
        if now - self._last_start_attempt < 1.0:
            return False
        self._last_start_attempt = now
        self._stop.clear()
        self._ready.clear()
        with self._state_lock:
            self._error = ""
        self._thread = threading.Thread(target=self._run, name="external-ft-rtde", daemon=True)
        self._thread.start()
        self._ready.wait(timeout=2.0)
        return self.healthy

    def stop(self) -> None:
        self._stop.set()
        connection = self._connection
        if connection is not None:
            try:
                connection.disconnect()
            except Exception:
                pass
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.5)
        self._thread = None
        with self._state_lock:
            self._healthy = False

    def _current_wrench(self) -> list[float]:
        with self._wrench_lock:
            # Never leave a stale simulated contact applied if the physics loop
            # has stopped updating while this socket thread is still alive.
            if time.monotonic() - self._wrench_updated_at > 0.1:
                return [0.0] * 6
            return list(self._wrench)

    def _run(self) -> None:
        connection = None
        try:
            import rtde.rtde as rtde

            connection = rtde.RTDE(self.host, 30004)
            self._connection = connection
            connection.connect()
            connection.get_controller_version()
            output = connection.send_output_setup(
                ["timestamp"], ["DOUBLE"], frequency=self.frequency
            )
            input_data = connection.send_input_setup(
                ["external_force_torque"], ["VECTOR6D"]
            )
            if output is None or input_data is None or not connection.send_start():
                raise RuntimeError("URControl rejected the external F/T RTDE recipes")

            input_data.external_force_torque = self._current_wrench()
            if not connection.send(input_data):
                raise RuntimeError("initial external F/T RTDE write failed")
            with self._state_lock:
                self._healthy = True
            self._ready.set()
            self.emit("External F/T stream connected · dedicated 500 Hz RTDE recipe")

            while not self._stop.is_set():
                if connection.receive() is None:
                    raise RuntimeError("external F/T RTDE output stream ended")
                input_data.external_force_torque = self._current_wrench()
                if not connection.send(input_data):
                    raise RuntimeError("external F/T RTDE write failed")
        except Exception as exc:
            if not self._stop.is_set():
                logger.warning("External F/T RTDE stream failed: %s", exc)
                with self._state_lock:
                    self._error = str(exc)
                self.emit(f"External F/T stream offline · {exc}")
        finally:
            with self._state_lock:
                self._healthy = False
            self._ready.set()
            if connection is not None:
                try:
                    connection.disconnect()
                except Exception:
                    pass
            self._connection = None
