# UR20 contact bridge

The Python bridge has three jobs:

1. Receive URSim `actual_q`, TCP pose, robot mode, and safety state through `ur_rtde`.
2. Apply those six joints to the official UR20 MuJoCo model and step floor/box/J6 contact at
   500 Hz.
3. Serialize Home, Press, Slide, and Stop commands while publishing 60 Hz browser telemetry.

J6 is a 100 mm-diameter cylinder that always collides with the box and ground. A dedicated RTDE
socket owns `external_force_torque` and refreshes the MuJoCo wrench at the controller's 500 Hz
cadence. The motion interface uses `FLAG_NO_EXT_FT`, so the two RTDE clients never reserve the
same input variable. There is no threshold or `triggerProtectiveStop()` fallback in this branch.

URSim uses that signal in `force_mode` and reports it through `actual_TCP_force`, but the measured
`collision_detection_ratio` remained zero during a 400 N injected contact. The native wrench
plumbing works; a contact-force-derived protective stop is not yet proven. A 25 ms MuJoCo contact
and conservative force-mode gain/damping remove the previous 0–400 N closed-loop chatter without
adding a long contact debounce.

URControl terminates its uploaded RTDE script after a p-stop. The bridge marks that control
connection stale, re-uploads the script after the operator unlocks the stop, and queues Home so
the arm can move upward without repeatedly stopping on the same latched contact episode.
On a normal shutdown the bridge first disables external F/T, stops the uploaded control script,
and only then closes the dedicated RTDE socket. This prevents a spurious C207
fieldbus-disconnected protective stop during container rebuilds.

`app.torque_probe` contains a 500 Hz Jacobian-transpose coupling experiment. It is explicitly
locked to URSim hostnames. URSim accepts `directTorque()` and mirrors ideal target/current torque,
but does not move its joints in torque mode, so neither collision nor position-deviation observers
can be exercised through that path. Universal Robots documents the same URSim limitation in its
official direct-torque example.

`app.joint_dynamics` is the opt-in in-process path used with
`compose.urcontrol-dynamics.yaml`. It maps the MuJoCo TCP wrench through the live Jacobian transpose,
steps a bounded/damped joint-compliance model, and transactionally publishes position, velocity,
measured-current, torque, and wrench state to `/contact-coupling/state.bin`. URControl's guarded
ELF32 hook consumes it at the real `RealRobotDeviceSim` cycle seam. A 100 ms stale heartbeat disarms
the write automatically.

The hook is telemetry/dynamics coupling only: it has no p-stop threshold or stop API. URSim's
public collision and position-deviation ratios remained zero in direct residual probes. One long
force-mode run reached native C204A2 only after the old runtime re-uploaded a failed force program;
the bridge now latches an unexpected force-program stop and never retries within that command.

With `AUTO_PREPARE_URSIM=true`, control setup is an idempotent Dashboard state machine:
`POWER_OFF → power on → IDLE → brake release → RUNNING`. It is restricted to local URSim hostnames
and still requires PolyScope's live Remote mode before any RTDE control script is uploaded.
