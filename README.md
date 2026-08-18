# UR20 Contact Lab — URSim × MuJoCo

A local research workbench for coupling **MuJoCo contact physics into a real Universal Robots
controller**. PolyScope/URSim and a live MuJoCo force trace share the left column of the UI; a
textured Three.js view of the same UR20 fills the right. A Python bridge reads URSim's actual joint
state over RTDE, steps MuJoCo at 500 Hz, and feeds the resulting contact wrench back into
URControl.

The interesting question this repo chases: **can you make URSim's own safety observers react to
simulated contact?** The short answer so far is *not through any documented path*, and the long
answer is the [experiment ladder](#experiment-ladder) below.

> **Scope.** This is simulation research software. It is not a safety-rated control system, it has
> never been run against a physical robot, and nothing here should be read as validation of
> Universal Robots' certified safety functions.

---

## Contents

- [What runs today](#what-runs-today)
- [Architecture](#architecture)
- [Repository layout](#repository-layout)
- [Prerequisites](#prerequisites)
- [Quick start](#quick-start)
- [URSim setup](#ursim-setup)
- [Experiment ladder](#experiment-ladder)
- [Optional: in-process URControl coupling](#optional-in-process-urcontrol-coupling)
- [Verify](#verify)
- [Troubleshooting](#troubleshooting)
- [Attribution and licensing](#attribution-and-licensing)

---

## What runs today

- Official UR20 visual meshes and kinematic description, from Universal Robots' published assets.
- URSim `actual_q` mirrored into MuJoCo and Three.js at 500 Hz.
- Ground-mounted robot, a dynamic 180 × 180 × 160 mm box, and a 100 mm-diameter cylinder collider
  on J6. J6 collision with the box and the floor is always live; the wireframe is a display toggle.
- **Home** commands one linear move up to Z 410 mm without changing X/Y, and can never command a
  downward move.
- **Press** commands downward force mode only. **Slide** pushes the box 300 mm along ground X.
  Repeated button presses are serialized rather than stacked.
- A 12-second rolling force plot records the resultant, world axes, command transitions, and
  protective stops.
- A dedicated 500 Hz RTDE recipe owns `external_force_torque` and streams MuJoCo's J6 wrench into
  URControl. The motion interface uses `FLAG_NO_EXT_FT`, so the two RTDE clients never contend for
  the same input variable.
- A damped 25 ms MuJoCo contact, 6 ms wrench filter, and conservative force-mode gains settle a
  sustained press near 205 N instead of chattering between 0 and 400 N.

**The bridge never calls `triggerProtectiveStop()`.** Any protective stop visible in PolyScope was
issued by URControl's own safety system. That constraint is what makes the negative results below
worth anything.

## Architecture

```
┌─────────────────────────────────────┐      ┌──────────────────────────────────┐
│  Browser · localhost:3000           │      │  URSim container (linux/amd64)   │
│  ┌───────────────┬───────────────┐  │      │  ┌────────────────────────────┐  │
│  │ noVNC         │ Three.js UR20 │  │      │  │ PolyScope GUI    :6080     │  │
│  │ PolyScope     │ + force plot  │  │      │  ├────────────────────────────┤  │
│  └───────────────┴───────────────┘  │      │  │ URControl                  │  │
└───────────────┬─────────────────────┘      │  │  · Dashboard      :29999   │  │
                │ WebSocket /ws (60 Hz)      │  │  · RTDE           :30004   │  │
                │ telemetry + commands       │  │  · safety observers        │  │
                ▼                            │  └─────────────┬──────────────┘  │
┌─────────────────────────────────────┐      └────────────────┼─────────────────┘
│  Python bridge · localhost:8000     │                       │
│                                     │   actual_q, TCP pose, │
│   runtime.py    command state       │◀──  robot mode,       │
│      │          machine, telemetry  │     safety status     │
│      ▼                              │                       │
│   physics.py    MuJoCo UR20 twin    │                       │
│      │          500 Hz, contact     │   external_force_     │
│      ▼          solref 25 ms        │   torque @ 500 Hz     │
│   external_ft   dedicated RTDE ─────┼──────────────────────▶│
│   .py           recipe              │   (dedicated socket)  │
│                                     │                       │
│   joint_dynamics.py ──▶ /contact-coupling/state.bin ────────┼──▶ ELF32 hook
│   (opt-in)      bounded compliance      shm, odd/even seq   │    (opt-in image)
└─────────────────────────────────────┘                       │
```

Three things are worth noticing in that diagram:

1. **Two independent RTDE connections.** One owns motion/control, one owns `external_force_torque`.
   Sharing a single recipe caused input-variable contention.
2. **MuJoCo is the physics authority, URSim is the controller authority.** Joint positions flow
   URSim → MuJoCo; contact wrenches flow MuJoCo → URSim. Neither side simulates the other's job.
3. **The shared-memory path is opt-in and isolated.** It only exists in a separately built image
   (`compose.urcontrol-dynamics.yaml`) and disarms itself if the writer's heartbeat goes stale.

## Repository layout

| Path | What it is |
| --- | --- |
| `app/` | Next.js/vinext UI — the combined PolyScope + Three.js + force-plot workbench |
| `bridge/` | Python RTDE ↔ MuJoCo bridge (FastAPI, 500 Hz loop). See [`bridge/README.md`](bridge/README.md) |
| `bridge/app/physics.py` | MuJoCo UR20 twin, contact model, wrench filtering |
| `bridge/app/runtime.py` | Command state machine, telemetry, URSim auto-prepare |
| `bridge/app/external_ft.py` | Dedicated 500 Hz `external_force_torque` RTDE recipe |
| `bridge/app/torque_probe.py` | `directTorque()` Jacobian-transpose experiment (diagnostic only) |
| `bridge/app/joint_dynamics.py` | Bounded joint-compliance model + shared-memory publisher |
| `ursim_patch/` | URSim-only URControl research patches. See [`ursim_patch/README.md`](ursim_patch/README.md) |
| `docs/` | [Approach comparison](docs/ursim-collision-coupling-options.md) · [binary/patch notes](docs/ursim-urcontrol-patch-notes.md) |
| `public/ur20/` | Official UR20 visual assets, under Universal Robots' T&Cs |
| `tests/` | Rendered-HTML smoke tests |

## Prerequisites

- **Docker** with Compose v2. The URSim image is `linux/amd64` only.
- **Node.js ≥ 22.13.0** and npm, for the UI.
- Roughly 4 GB of free RAM for URSim, more under emulation.
- Apple Silicon works but runs URSim under QEMU emulation — expect several minutes to first boot.

No Python install is needed on the host; the bridge runs in its own container.

## Quick start

```bash
docker compose up -d --build
npm install
npm run dev
```

Then open <http://localhost:3000>.

| Surface | URL |
| --- | --- |
| Combined UI | <http://localhost:3000> |
| PolyScope / noVNC | <http://localhost:6080/vnc.html?host=localhost&port=6080> |
| Bridge health | <http://localhost:8000/health> |
| Bridge telemetry | `ws://localhost:8000/ws` |
| UR Dashboard | `localhost:29999` |
| RTDE | `localhost:30004` |

All container ports bind to `127.0.0.1` only.

During normal development, rebuild just the bridge so URSim is not recreated and its named volumes
(`ursim_polyscope`, `ursim_control`, `ursim_programs`, `ursim_gui`) keep your configuration:

```bash
docker compose up -d --build --no-deps bridge
```

## URSim setup

Motion commands require Remote Control mode. Once per fresh volume set:

1. In PolyScope: **Hamburger menu → Settings → System → Remote Control**, and enable it.
2. Select **Remote** at the top right of PolyScope.
3. Power on the UR20 and release its brakes.

With `AUTO_PREPARE_URSIM=true` (the default in `compose.yaml`), the bridge runs step 3 for you as an
idempotent Dashboard state machine — `POWER_OFF → power on → IDLE → brake release → RUNNING` — after
a cold controller replacement. It is restricted to local URSim hostnames, and it still refuses to
upload any control script until PolyScope reports live Remote mode.

## Experiment ladder

Each rung is a real attempt to make URControl's *own* collision observer respond to MuJoCo contact,
with the result as measured rather than as hoped. Full table in
[`docs/ursim-collision-coupling-options.md`](docs/ursim-collision-coupling-options.md).

| # | Approach | Measured result | Verdict |
| --- | --- | --- | --- |
| 1 | Call `protective_stop()` from URScript | Works — a real URControl stop | Rejected: scripted, proves nothing about the observer |
| 2 | Drop the external F/T stream | C207 fieldbus-disconnected stop | Rejected: right mechanism, wrong semantics |
| 3 | Inject external TCP wrench via RTDE | ~401 N appears in `actual_TCP_force`; `collision_detection_ratio` stays `0` | Drives force mode; does **not** reach the collision observer |
| 4 | `directTorque()` through `ur_rtde` | Command accepted, 140 Nm-norm held 8 s; **zero** joint motion, zero observer ratios | URSim documented limitation, not a bug |
| 5 | Patch live `RealRobotDeviceSim` at 500 Hz | Fields change in-cycle and the coupling is proven live; `+3 A` J6 current and `+0.10 rad` encoder residual probes still left both ratios hard-zero | Deepest working URSim-only coupling; observer still unproven |
| 6 | Re-enable the simulated collision observer in `URControl` | Not yet attempted | Next unsupported binary experiment |
| 7 | Emulate physical joint hardware (URControl outside `-r`) | Not yet attempted | Closest to native behavior; substantial and undocumented |
| 8 | Physical UR20 or vendor HIL | — | The actually supported validation path |

### Two honest caveats

- **Rung 4 is expected.** Universal Robots' own
  [direct torque control example](https://docs.universal-robots.com/Universal_Robots_ROS_Documentation/rolling/doc/ur_client_library/doc/examples/direct_torque_control.html)
  states that torque commands have no effect in URSim. `torque_probe.py` is kept as a
  hardware-locked-out diagnostic and is deliberately **not** wired into Press.
- **Rung 5 did once reach a native `C204A2` position/velocity sanity stop** during a long force-mode
  run — but only after an RTDE program retry loop that has since been removed. That confounder means
  it is *not* claimed as a clean collision-observer success. The bridge now latches an unexpected
  force-program stop and never retries within a command.

The summary: the native wrench plumbing works and is observable. A contact-force-derived protective
stop from URSim's own safety system is still unproven, and this repo does not fake one.

## Optional: in-process URControl coupling

Rung 5 above. This builds a **derived, URSim-only** image that preloads a hash-pinned ELF32 hook,
writing bounded MuJoCo-derived encoder, velocity, and current residuals into URControl's live
`simulation_dev::RealRobotDeviceSim` object at its existing 500 Hz cycle seam.

```bash
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml up -d --build
```

Guardrails, all enforced rather than documented:

- the Docker build **fails** unless the stock binary's SHA-256 is exactly
  `ff8a793ae5e73113a5f16dd281686107e75568dec2e1c042a85fdde3484cf5a5`;
- the stock executable is preserved as `/ursim/URControl.stock-5.25.2` and never modified in place;
- the runtime seam re-checks the exact return address and the `RealRobotDeviceSim` vptr on
  *every* write;
- the shared-memory writer uses an odd/even sequence transaction;
- a 100 ms stale-heartbeat watchdog disarms the write automatically;
- NaN and out-of-range states are bounded by the Python publisher;
- **the hook contains no force threshold and no stop API** — no `triggerProtectiveStop()`, nothing
  equivalent.

Hook status, visible in `/health` as `dynamics_hook_status` and in browser telemetry:

| Value | Meaning |
| ---: | --- |
| `0` | never mapped / unavailable |
| `1` | mapped, but disarmed or writer heartbeat stale (>100 ms) |
| `2` | armed, applying a no-contact state |
| `3` | armed, applying a MuJoCo contact state |

Rollback is a compose flag — the vendor image supplies its untouched `/ursim/URControl`, and the
named PolyScope/installation volumes survive:

```bash
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml down
docker compose up -d ursim bridge
```

No host file and no physical controller is modified by any of this. Offsets, trace recipe, evidence,
and startup recovery live in
[`docs/ursim-urcontrol-patch-notes.md`](docs/ursim-urcontrol-patch-notes.md).

## Verify

```bash
npm run lint
npm test
curl http://localhost:8000/health
```

A healthy bridge reports `ur_connected: true` and a `loop_hz` near 500.

## Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| URSim takes many minutes to boot | Expected on Apple Silicon — the `linux/amd64` image runs under QEMU. |
| Motion commands are refused | PolyScope is not in live Remote mode. See [URSim setup](#ursim-setup). |
| `ur_connected: false` | URSim is still booting, or the brakes were never released. Check `docker compose logs ursim`. |
| C207 protective stop on rebuild | The external F/T stream dropped. On clean shutdown the bridge disables external F/T, stops the uploaded script, then closes the dedicated socket — check for a hard kill instead. |
| PolyScope settings keep resetting | The `ursim_*` named volumes were removed. Rebuild with `--no-deps bridge` rather than recreating URSim. |
| `dynamics_hook_status` stuck at `1` | Writer heartbeat is stale (>100 ms) or the hook is disarmed. Confirm the bridge is running with `URCONTROL_DYNAMICS_COUPLING=true`. |

## Attribution and licensing

- **UR20 graphical assets** in `public/ur20/` are Universal Robots' Graphical Documentation, used
  under Universal Robots' *Terms and Conditions for Use of Graphical Documentation*. The full terms
  ship alongside them in [`public/ur20/LICENSE.txt`](public/ur20/LICENSE.txt) and must remain there —
  the T&Cs permit public redistribution only as part of a package that includes a copy of them, and
  forbid removing embedded copyright notices. Use is limited to simulation, visualization, digital
  representation, path planning, and collision avoidance, and is non-commercial for hobbyists,
  students, and researchers.
- **URSim** is Universal Robots' simulator, pulled as the unmodified upstream image
  `universalrobots/ursim_e-series:5.25.2`. The patches in `ursim_patch/` build a *derived local
  image*; no vendor binary is redistributed by this repository.
- `ur_rtde` and `robot_descriptions` are third-party packages under their own licenses, pinned in
  [`bridge/requirements.txt`](bridge/requirements.txt).

Universal Robots, UR20, PolyScope, and URSim are trademarks of Universal Robots A/S. This project is
not affiliated with or endorsed by Universal Robots.
