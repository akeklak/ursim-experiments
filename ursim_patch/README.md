# URControl URSim-only research patches

This directory contains two hash-locked experiments for the exact stock
`universalrobots/ursim_e-series:5.25.2` URControl binary. They are restricted to
the container's simulated `-r` launch and are not physical-robot software.

## Runtime dynamics image

`Dockerfile.dynamics` preserves the verified vendor executable as
`/ursim/URControl.stock-5.25.2` and installs a wrapper at the original path. The
wrapper preloads the ELF32 hook only into the QEMU guest. The hook writes
bounded MuJoCo-derived encoder, velocity, and current residuals into the live
`simulation_dev::RealRobotDeviceSim` object at the controller's existing 500 Hz
cycle seam.

Run it only through the explicit override:

```sh
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml build ursim bridge
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml up -d
curl http://localhost:8000/health
```

Hook status values in shared memory and browser telemetry are:

| Value | Meaning |
| ---: | --- |
| `0` | never mapped / unavailable |
| `1` | mapped but disarmed or writer heartbeat stale (>100 ms) |
| `2` | armed and applying a no-contact state |
| `3` | armed and applying a MuJoCo contact state |

Safety properties of the implementation:

- the Docker build fails unless the stock binary SHA-256 is exactly
  `ff8a793ae5e73113a5f16dd281686107e75568dec2e1c042a85fdde3484cf5a5`;
- the runtime seam checks the exact return address and
  `RealRobotDeviceSim` vptr on every write;
- the shared-memory writer uses an odd/even sequence transaction;
- NaN/large states are bounded by the Python publisher;
- stale or disarmed input becomes a no-op;
- no force threshold or protective-stop function exists in this hook.

The built hook used for the 2026-08-17 live test has SHA-256
`6c230d9765000aa651f04679dda7f08329acdf49b6b03611329cf2897a7bf24e`.

## Static probes

`patch_urcontrol.py` always reads a stock binary and writes a different output
path; in-place patching is forbidden. `current-residual-probe` adds a small J6
measured-current residual. `current-limit-probe` is a deliberately coarse
field-identification probe and can cause a simulator safety fault. Neither is
the production demo path.

```sh
python ursim_patch/patch_urcontrol.py STOCK OUTPUT \
  --mode current-residual-probe
```

## Rollback

Stop the dynamics override and launch the base compose file:

```sh
docker compose -f compose.yaml -f compose.urcontrol-dynamics.yaml down
docker compose up -d ursim bridge
```

Named PolyScope/installation volumes remain intact. The vendor image supplies
its untouched `/ursim/URControl`; no host file or physical controller is ever
modified. See
[`../docs/ursim-urcontrol-patch-notes.md`](../docs/ursim-urcontrol-patch-notes.md)
for the offsets, evidence, test results, startup recovery, and current limit of
the experiment.
