from __future__ import annotations

import argparse
import json
import math
import time

import numpy as np

from .physics import UR20Twin


def _norm(values: list[float] | np.ndarray) -> float:
    return float(np.linalg.norm(np.asarray(values, dtype=float)))


def run(host: str, duration: float, push_force: float, reaction_scale: float) -> int:
    if host not in {"ursim", "127.0.0.1", "localhost"}:
        raise RuntimeError(
            "torque_probe is locked to URSim; it must not be pointed at physical hardware"
        )
    import rtde.rtde as rtde
    import rtde_control

    output_names = [
        "timestamp",
        "actual_q",
        "actual_qd",
        "actual_TCP_pose",
        "actual_TCP_force",
        "target_moment",
        "actual_current_as_torque",
        "safety_status_bits",
        "collision_detection_ratio",
        "joint_position_deviation_ratio",
    ]
    output_types = [
        "DOUBLE",
        "VECTOR6D",
        "VECTOR6D",
        "VECTOR6D",
        "VECTOR6D",
        "VECTOR6D",
        "VECTOR6D",
        "UINT32",
        "DOUBLE",
        "DOUBLE",
    ]

    monitor = rtde.RTDE(host, 30004)
    control = None
    stopped = False
    twin = UR20Twin()
    maximum = {
        "contact_force": 0.0,
        "commanded_joint_torque": 0.0,
        "collision_detection_ratio": 0.0,
        "joint_position_deviation_ratio": 0.0,
        "joint_speed": 0.0,
        "target_moment": 0.0,
        "actual_current_as_torque": 0.0,
    }

    try:
        monitor.connect()
        version = monitor.get_controller_version()
        if version[:2] < (5, 23):
            raise RuntimeError(f"directTorque requires PolyScope 5.23+, found {version}")
        if monitor.send_output_setup(output_names, output_types, frequency=500.0) is None:
            raise RuntimeError("URControl rejected torque-probe output recipe")
        if not monitor.send_start():
            raise RuntimeError("URControl would not start torque-probe telemetry")

        flags = (
            rtde_control.RTDEControlInterface.FLAG_UPLOAD_SCRIPT
            | rtde_control.RTDEControlInterface.FLAG_NO_EXT_FT
        )
        control = rtde_control.RTDEControlInterface(host, 500.0, flags)
        print(json.dumps({"event": "torque_probe_ready", "controller": version}))

        started = time.monotonic()
        next_report = started
        contact_started: float | None = None
        while time.monotonic() - started < duration:
            state = monitor.receive()
            if state is None:
                raise RuntimeError("URControl telemetry ended")

            safety_bits = int(state.safety_status_bits)
            if safety_bits & (1 << 2):
                stopped = True
                print(json.dumps({"event": "protective_stop", "safety_bits": safety_bits}))
                break

            q = [float(value) for value in state.actual_q]
            qd = [float(value) for value in state.actual_qd]
            physics = twin.sync(q)
            tcp_velocity = twin.tcp_velocity(qd)
            push_wrench = np.array([0.0, 0.0, -push_force, 0.0, 0.0, 0.0])
            reaction_wrench = np.asarray(physics.wrench_world, dtype=float) * reaction_scale

            # Cartesian damping prevents a gravity-compensated torque command
            # from turning the simulated arm into an undamped pendulum. The
            # MuJoCo wrench is applied with its physical sign through J^T.
            damping_wrench = np.concatenate(
                (-180.0 * tcp_velocity[:3], -12.0 * tcp_velocity[3:])
            )
            joint_damping = -np.asarray([7.0, 7.0, 5.0, 1.2, 1.0, 0.6]) * np.asarray(qd)
            torque = (
                twin.joint_torques_for_wrench(push_wrench + reaction_wrench + damping_wrench)
                + joint_damping
            )
            # These are experiment bounds, not a stop trigger. URControl still
            # owns and enforces the actual safety limits.
            torque = np.clip(torque, [-180, -180, -140, -45, -45, -30], [180, 180, 140, 45, 45, 30])
            if not control.directTorque(torque.tolist()):
                raise RuntimeError("directTorque command rejected")

            now = time.monotonic()
            if physics.contact_force > 5.0 and contact_started is None:
                contact_started = now
                print(json.dumps({"event": "contact", "force": physics.contact_force}))

            maximum["contact_force"] = max(maximum["contact_force"], physics.contact_force)
            maximum["commanded_joint_torque"] = max(
                maximum["commanded_joint_torque"], _norm(torque)
            )
            maximum["collision_detection_ratio"] = max(
                maximum["collision_detection_ratio"], float(state.collision_detection_ratio)
            )
            maximum["joint_position_deviation_ratio"] = max(
                maximum["joint_position_deviation_ratio"],
                float(state.joint_position_deviation_ratio),
            )
            maximum["joint_speed"] = max(maximum["joint_speed"], _norm(qd))
            maximum["target_moment"] = max(
                maximum["target_moment"], _norm(state.target_moment)
            )
            maximum["actual_current_as_torque"] = max(
                maximum["actual_current_as_torque"], _norm(state.actual_current_as_torque)
            )

            tcp_z = float(state.actual_TCP_pose[2])
            if tcp_z < 0.115 or _norm(qd) > 2.5:
                print(
                    json.dumps(
                        {
                            "event": "probe_failsafe",
                            "tcp_z": tcp_z,
                            "joint_speed": _norm(qd),
                        }
                    )
                )
                break
            if now >= next_report:
                print(
                    json.dumps(
                        {
                            "event": "sample",
                            "elapsed": round(now - started, 3),
                            "tcp_z": round(tcp_z, 4),
                            "contact_force": round(physics.contact_force, 1),
                            "torque_norm": round(_norm(torque), 1),
                            "target_moment": round(_norm(state.target_moment), 1),
                            "actual_current_torque": round(
                                _norm(state.actual_current_as_torque), 1
                            ),
                            "collision_ratio": round(float(state.collision_detection_ratio), 4),
                            "deviation_ratio": round(
                                float(state.joint_position_deviation_ratio), 4
                            ),
                        }
                    )
                )
                next_report = now + 0.1
    finally:
        if control is not None:
            if not stopped:
                try:
                    control.stopJ(12.0, False)
                except Exception:
                    pass
            try:
                control.stopScript()
            except Exception:
                pass
            try:
                control.disconnect()
            except Exception:
                pass
        try:
            monitor.send_pause()
        except Exception:
            pass
        monitor.disconnect()

    print(json.dumps({"event": "result", "protective_stop": stopped, **maximum}))
    return 0 if stopped else 2


def main() -> int:
    parser = argparse.ArgumentParser(description="UR20 MuJoCo-to-URSim torque coupling probe")
    parser.add_argument("--host", default="ursim")
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--push-force", type=float, default=140.0)
    parser.add_argument("--reaction-scale", type=float, default=1.0)
    args = parser.parse_args()
    if not math.isfinite(args.push_force) or args.push_force <= 0.0:
        parser.error("--push-force must be positive")
    return run(args.host, args.duration, args.push_force, args.reaction_scale)


if __name__ == "__main__":
    raise SystemExit(main())
