# UR20 Contact Lab — URSim × MuJoCo

A local UR20 contact-simulation workbench. PolyScope/URSim and a live MuJoCo force trace share
the left column; a textured Three.js view of the same robot fills the right. A Python `ur_rtde`
bridge reads the real URSim joint state and runs MuJoCo at 500 Hz.

## Current demo

- Official UR20 visual and kinematic descriptions.
- URSim actual joint positions mirrored into MuJoCo and Three.js at 500 Hz.
- Ground-mounted robot, dynamic box, and a 100 mm J6 cylinder contact body.
- J6 collision with the box and floor is always active; the wireframe is display-toggleable.
- Home commands one linear upward move to 410 mm without changing X/Y.
- Press commands only downward force mode; repeated button presses are serialized safely.
- A 12-second force plot records the resultant, world axes, command transitions, and p-stops.
- A dedicated 500 Hz RTDE recipe streams MuJoCo's J6 wrench into URControl's
  `external_force_torque` input. The bridge never calls `triggerProtectiveStop()`; any p-stop shown
  in PolyScope is issued by URControl's own safety system.
- Current URSim finding: the injected wrench drives `force_mode` and appears in
  `actual_TCP_force`, but it does not raise `collision_detection_ratio` and therefore did not
  produce a force-derived p-stop at 400 N. That controller-native stop path remains an open
  experiment; this branch does not fake it.
- A damped 25 ms MuJoCo contact, 6 ms sensor filter, and conservative UR force-mode gains let a
  sustained press settle near 205 N instead of chattering between 0–400 N.

### Joint-dynamics coupling

`bridge/app/torque_probe.py` implements the next-stage coupling directly: MuJoCo's world-frame
contact wrench is mapped through the live UR20 Jacobian transpose and sent with `directTorque()`
at 500 Hz. It simultaneously records target/actual joint torque, joint motion, contact force,
`collision_detection_ratio`, and `joint_position_deviation_ratio`.

On URSim 5.25.2, a bounded 140 Nm-norm command was accepted for eight seconds, but the simulator
reported exactly zero joint motion and zero safety-observer ratios. This matches Universal Robots'
official torque-control example, which states that torque commands have no effect in URSim:
<https://docs.universal-robots.com/Universal_Robots_ROS_Documentation/rolling/doc/ur_client_library/doc/examples/direct_torque_control.html>.
The probe is kept as a hardware-locked-out diagnostic, not wired into Press.

The next layer is now implemented as an explicit URSim-only derived image. A hash-pinned ELF32
runtime hook writes MuJoCo's bounded joint-compliance position, velocity, and current residuals
directly into URControl's live `simulation_dev::RealRobotDeviceSim` object at 500 Hz. The stock
binary is preserved, shared input has a 100 ms stale watchdog, and the hook has no stop threshold
or `triggerProtectiveStop()` call.

The coupling is proven live, but the result is nuanced: even `+3 A` J6 current and `+0.10 rad`
encoder probes left URSim's collision/deviation ratios hard-zero. A long force-mode experiment
did reach a native `C204A2` position/velocity sanity stop, but only after an RTDE program retry
loop; that confounder has been removed and the result is not claimed as a clean collision-observer
success. See [the approach table](docs/ursim-collision-coupling-options.md) and
[binary notes](docs/ursim-urcontrol-patch-notes.md).

This is simulation software, not a safety-rated control system.

## Run

```bash
docker compose up -d --build
npm install
npm run dev
```

Open <http://localhost:3000>. URSim can take several minutes to boot on Apple Silicon because
the `linux/amd64` image runs under emulation.

To opt into the experimental in-process joint-dynamics coupling:

```bash
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml up -d --build
```

The bridge automatically powers the simulated robot and releases its brakes after a cold
controller replacement. Motion is still refused until PolyScope's live Remote mode is true.

- Combined UI: <http://localhost:3000>
- PolyScope/noVNC: <http://localhost:6080/vnc.html?host=localhost&port=6080>
- Bridge health: <http://localhost:8000/health>
- Dashboard: `localhost:29999`
- RTDE: `localhost:30004`

## URSim setup

Motion commands require Remote Control mode:

1. In PolyScope, open **Hamburger menu → Settings → System → Remote Control** and enable it.
2. Select **Remote** at the top right of PolyScope.
3. Power on the UR20 and release its brakes.

The `ursim_polyscope`, `ursim_control`, `ursim_programs`, and `ursim_gui` Docker volumes preserve
the simulator configuration. During normal development, rebuild only the bridge so URSim is not
recreated:

```bash
docker compose up -d --build --no-deps bridge
```

## Verify

```bash
npm run lint
npm test
curl http://localhost:8000/health
```
