# URSim 5.25.2 URControl coupling lab notes

This is the reproducible record for the unsupported URSim-only experiment that
couples MuJoCo joint dynamics into URControl. It is not a physical-robot patch
and does not validate Universal Robots' certified safety system.

## Target fingerprint

| Item | Value |
| --- | --- |
| Container image | `universalrobots/ursim_e-series:5.25.2` |
| Robot model | `UR20` |
| Controller path | `/ursim/URControl` |
| Controller format | stripped ELF32 i386, `ET_EXEC` |
| Controller SHA-256 | `ff8a793ae5e73113a5f16dd281686107e75568dec2e1c042a85fdde3484cf5a5` |
| Required launch mode | `/ursim/URControl -m 5.25.2 -r` |
| Loop rate | 500 Hz / 2 ms |

The patch launcher must fail closed unless the hash, version, robot model, and
simulated `-r` launch mode all match. It must never accept a robot IP or an
arbitrary binary path.

## What the public interfaces proved

- Official RTDE external F/T input made URControl report approximately 401 N
  in `actual_TCP_force`, but `collision_detection_ratio` stayed at `0`.
- `directTorque()` was accepted in URSim, but joint velocity remained zero and
  the target/actual current channels mirrored the simulator baseline.
- Disconnecting the external F/T stream causes C207 (fieldbus input
  disconnected). That is a real controller safety fault, but not collision
  detection and not an acceptable substitute.
- The earlier scripted `triggerProtectiveStop()` path has been removed from the
  organic-observer branch.

These results point below TCP-wrench injection: URControl's collision observer
needs encoder/current/dynamics disagreement from its simulated robot device.

## Reverse-engineering map

### Decoy class: `dev::SimulationDevice`

| Item | Value |
| --- | --- |
| RTTI name | `N3dev16SimulationDeviceE` |
| Typeinfo VA | `0x0a20a29c` |
| Live vptr | `0x0a20a588` |
| Constructor | `0x084986d0` |
| Object size | `0x0fbc` |

Execution tracing across `0x08496300+0x3d00` showed that normal joint motion
only visits transform/accelerometer and robot-mode helpers (`0x08499af0`,
`0x08499d40`, `0x08499f30`, `0x08499b5a`, and `0x08497650`). A controlled J6
motion did not exercise a motor/encoder path here. This class is not the plant
to patch.

### Active class: `simulation_dev::RealRobotDeviceSim`

| Item | Value |
| --- | --- |
| RTTI name | `N14simulation_dev18RealRobotDeviceSimE` |
| Type name VA | `0x0a22d720` |
| Typeinfo VA | `0x0a22d748` |
| Live vptr | `0x0a22d790` |
| Destructor slots | `0x0868c710`, `0x0868cc40` |
| Object size | `0x268c` |
| Observed object address | `0x0b4e0800` (run-specific) |

At RTDE `actual_q` serialization breakpoint `0x087a7c16`, `ESI` pointed to the
`RealRobotDeviceSim` object. The 48-byte local vector copied to global
`0x0abed7e0` exactly matched the six RTDE `actual_q` doubles. That global is a
serializer temporary, not the persistent plant state.

Candidate six-double state blocks inside `RealRobotDeviceSim`:

```text
0x01d8 0x0220 0x02b0 0x02e0
0x03a0 0x03d0 0x0400 0x0430 0x0460 0x0490 0x04c0
0x04f0 0x0520 0x0550 0x0580 0x05b0 0x05e0 0x0610
0x06d0 0x0700 0x0730 0x0760
```

The J6 motion diff resolved the principal blocks:

| Offset | Meaning | Evidence |
| ---: | --- | --- |
| `0x1d8` | encoder joint position | J6 changed from `6.2521853` to `6.2800786` rad |
| `0x220` | encoder joint velocity | J6 read exactly `0.08` rad/s during the trace move |
| `0x250` | joint acceleration/derived velocity block | J6 changed with the motion |
| `0x490` | target joint moment | values exactly matched RTDE `target_moment` |
| `0x4f0` | simulated current command | values tracked RTDE current command at steady state |
| `0x520` | simulated measured-current snapshot | copied from `+0x4f0` every cycle at `0x08689733` |
| `0x550` | absolute current limits | six positive joint-specific limits |
| `0x580` | current lower bounds | equals command minus `+0x550` |
| `0x5b0` | current upper bounds | equals command plus `+0x550` |
| `0x6d0`/`0x760` | TCP pose copies | matched RTDE `actual_TCP_pose` |

The stock simulator therefore collapses command and measurement at
`0x08689733`: three 16-byte moves copy all six doubles from `+0x4f0` to
`+0x520`. That eliminates the motor-current residual a physical collision
observer would normally see.

### Current-channel probes

The hash-locked patcher is `ursim_patch/patch_urcontrol.py`. It always writes a
new binary and refuses in-place modification.

The first `current-limit-probe` changed only the three source displacements at
file offsets `0x642737`, `0x642755`, and `0x642764`, redirecting the measured
snapshot from `+0x4f0` to `+0x550`. URControl immediately logged its target,
minimum, maximum, and actual currents, then entered `SAFETY_MODE_FAULT`. This
proved that `+0x520` is the measured-current channel, but the deliberately huge
residual was rejected by hardware-plausibility checks before collision
detection. It was not counted as a successful protective-stop result.

The refined `current-residual-probe` extends the existing executable segment
only into its unused alignment page, redirects the existing `clock_gettime`
call through a 40-byte code cave, preserves that call, and adds `0.20 A` to the
measured J6 current at `+0x548`. This keeps the residual in range and is used to
measure native `collision_detection_ratio` behavior.

Live results were:

| Probe | URControl result |
| --- | --- |
| J6 measured-current residual `+0.20 A` | RTDE saw the residual; `collision_detection_ratio=0`; safety remained normal |
| J6 measured-current residual `+1.00 A` | ratio `0`; safety remained normal |
| J6 measured-current residual `+3.00 A` | ratio `0`; safety remained normal |
| J6 encoder offset `+0.10 rad` for 2 s | `joint_position_deviation_ratio=0`; safety remained normal |

Those values were written inside `RealRobotDeviceSim`, not into an RTDE output
buffer. The result is strong evidence that URSim's `-r` path disables or
bypasses the normal collision/deviation observer before those public ratios are
published.

Useful vtable slots found so far:

| Slot | Function | Observation |
| ---: | --- | --- |
| 34 | `0x08687d40` | state-update candidate |
| 35 | `0x086872c0` | state-update candidate |
| 36 | `0x08685bc0` | state-update candidate |
| 37 | `0x086887c0` | state-update candidate |
| 38 | `0x08685d00` | state-update candidate |
| 39 | `0x08685de0` | state-update candidate |
| 40 | `0x086885b0` | state-update candidate |
| 41 | `0x08685f00` | returns `this + 0x7c0` |
| 42 | `0x08687f80` | state-update candidate |
| 43 | `0x086895a0` | major simulation-cycle candidate |
| 62 | getter | returns `this + 0x1d8` |
| 63 | getter | returns `this + 0x2e0` |
| 65/66 | getter | returns `this + 0x220` |
| 69 | getter | returns `this + 0x2b0` |
| 71/72/74/76 | copy getter | copies 48 bytes from `+0x6d0/+0x760/+0x700/+0x730` |
| 77-83 | getter | returns `+0x3a0` through `+0x4c0` in 48-byte steps |
| 92-94 | getter | returns `+0x550/+0x580/+0x5b0` |
| 190-192 | getter | returns `+0x4f0/+0x520/+0x2454` |
| 195 | getter | returns `+0x5e0` |

## Implemented 500 Hz runtime hook

The deployed dynamics image does not overwrite the stock executable. It
renames the verified binary to `/ursim/URControl.stock-5.25.2`, installs a small
wrapper at `/ursim/URControl`, and applies a 32-bit `LD_PRELOAD` only inside the
QEMU guest with `QEMU_SET_ENV`. The host QEMU loader is untouched.

The hook interposes the cycle's existing `clock_gettime()` call and applies
state only when all guards match:

- return address `0x08689777`;
- live object vptr `0x0a22d790`;
- shared-memory magic/version and an even sequence number;
- armed flag and a heartbeat newer than 100 ms.

MuJoCo publishes a damped six-joint compliance state at 500 Hz. Its world TCP
wrench is converted with the live UR20 Jacobian transpose (`J^T wrench`) into
joint torque, then into bounded encoder-position, velocity, and measured-current
offsets. A stale or missing writer makes the hook a no-op. There is no force
threshold and no call to `triggerProtectiveStop()`.

| Artifact | Role |
| --- | --- |
| `ursim_patch/contact_coupling.h` | Byte-exact shared-memory ABI |
| `ursim_patch/urcontrol_contact_hook.c` | Guarded `RealRobotDeviceSim` state injection |
| `ursim_patch/urcontrol_contact_hook.S` | i386 `clock_gettime` interposer preserving EBX/device and return address |
| `ursim_patch/run_urcontrol_with_hook.sh` | Local state file plus guest-only preload |
| `ursim_patch/Dockerfile.dynamics` | Hash-pinned derived URSim image |
| `bridge/app/joint_dynamics.py` | 500 Hz MuJoCo compliance/current publisher |
| `compose.urcontrol-dynamics.yaml` | Shared volume and explicit opt-in |

Verified fingerprints on 2026-08-17:

```text
stock URControl  ff8a793ae5e73113a5f16dd281686107e75568dec2e1c042a85fdde3484cf5a5
runtime hook     6c230d9765000aa651f04679dda7f08329acdf49b6b03611329cf2897a7bf24e
live device      0x0b4e0800 (heap address is run-specific)
```

The live hook incremented its applied-cycle counter at controller cadence and
reported status `2` while armed and `3` during MuJoCo contact. Diagnostics
captured the current/position values immediately before and after each write.

### C204A2 observation and validity

A sustained Press eventually made force mode exceed its position envelope.
The old bridge then automatically re-uploaded the RTDE script four times. On
the last retry URControl reported `checkForPositionAndVelocityInconsistency`
and issued the native protective stop `C204A2`.

This proves that the coupled state can reach URControl's internal sanity path;
it was not C207 and no stop API was called. It is **not** counted as a clean
contact/collision-observer success because the repeated program starts were a
confounding input. The bridge now latches force mode off as soon as the running
program stops and requires a new explicit command. It never re-uploads the
program automatically during the same Press/Slide episode.

## Trace recipe

The image's QEMU supports filtered translation-block tracing:

```sh
qemu-i386 -d exec,nochain -dfilter 0x8685600+0x4200 -D /tmp/real-robot-sim.trace \
  /ursim/URControl -m 5.25.2 -r
```

For guest debugging, launch QEMU with `-g 1234` and attach
`gdb-multiarch` to `127.0.0.1:1234`. The debug controller must be restored to
the normal image entrypoint afterward; otherwise PolyScope and URControl can
temporarily disagree about safety setup and RTDE script uploads.

## Patch design and limits

The implemented patch is reversible and packaged with the container rather
than modifying the vendor image:

1. Verify the exact SHA-256 above and verify `ROBOT_MODEL=UR20`.
2. Verify the controller command line contains `-r` and version `5.25.2`.
3. Preserve the original binary read-only.
4. Identify `RealRobotDeviceSim` from its vptr at the guarded cycle seam, never
   from a fixed heap address.
5. Feed MuJoCo position, velocity, and motor-current/torque-equivalent state at
   500 Hz through a local-only IPC channel.
6. Hook the smallest confirmed state-update seam in slot 43 / `0x086895a0` and
   leave command, safety, and RTDE code intact.
7. Observe `collision_detection_ratio` and safety status directly. Never call
   `triggerProtectiveStop()` as a fallback.
8. Refuse the build on hash mismatch and become a no-op on stale feedback, bad
   identity, or loss of the armed flag.

The remaining binary question is the simulation-mode branch that makes the
collision and position-deviation ratios stay hard-zero. Re-enabling that
observer is a separate experiment; enlarging encoder/current offsets is not a
valid substitute.

## Startup recovery and persistent remote mode

Remote control is persisted in the named `ursim_polyscope` volume at:

```properties
/ursim/.polyscope/remotecontrol.properties
RemoteControlEnabled=true
```

After a controller replacement or restart, the bridge performs this idempotent
Dashboard sequence itself:

1. wait for Dashboard port 29999 and a non-empty banner;
2. wait for safety status `NORMAL`;
3. send `power on` while robot mode is `POWER_OFF`;
4. wait for `IDLE`, then send `brake release`;
5. wait for `RUNNING`;
6. require `is in remote control` to return `true` before uploading a control
   script;
7. reconnect RTDE receive, external F/T, and the serialized control interface.

On 2026-08-17 a cold derived-image deployment was recovered automatically from
`POWER_OFF` through `IDLE` to `RUNNING / NORMAL`. The persisted preference file
remained true, although PolyScope's live mode still required one GUI toggle
after the controller replacement. The bridge deliberately refuses motion while
that live check is false.

## Home invariant

Home is intentionally Cartesian Z-only: it copies the current TCP pose and
changes only `pose[2]`, using `max(0.410 m, current Z)` so it can never command
downward motion. Press is also Z-only in force mode. Neither command may
change X/Y, orientation, or intentionally rotate J1. A debugger/controller
restart restored a valid but azimuthally wrong joint pose, so that one-time J1
realignment must be performed explicitly before resuming the Home/Press test;
it must not be hidden inside Home.

The corrected UR20 staging pose is:

```text
[-2.6696674070227813, -1.7271, -2.203, -0.808, 1.5951, -0.031]
```

Only J1 differs from URSim's cold default
`[-1.6007, -1.7271, -2.203, -0.808, 1.5951, -0.031]`. RTDE verified the exact
corrected target after the dynamics-controller replacement. This is a separate
one-time staging move, not Home behavior.

## Build and deployment

```sh
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml build ursim bridge
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml up -d --force-recreate
```

The dynamics override is explicit. Plain `docker compose up` continues to use
the vendor image and contains no binary hook. Successful deployment must show:

- URSim image `contact-lab-ursim-joint-dynamics:5.25.2`;
- stock hash exactly as listed above;
- `/health` fields `dynamics_coupling_active=true` and hook status `2` at idle;
- hook status `3` only during MuJoCo contact;
- Dashboard `RUNNING / NORMAL`, remote control true, and 500 Hz RTDE.

## Rollback

- Stop the patched controller.
- Remove the patch/preload/runtime-hook environment from the URSim service.
- Start the untouched `/ursim/URControl` whose hash matches the fingerprint.
- Run the startup recovery sequence above.
- Confirm Dashboard `RUNNING / NORMAL`, remote control `true`, RTDE at 500 Hz,
  and a zero idle `collision_detection_ratio` before motion.
