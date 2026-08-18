# UR20 Contact Lab — URSim × MuJoCo

A local UR20 contact-simulation workbench. PolyScope/URSim and a live MuJoCo force trace share
the left column; a textured Three.js view of the same robot fills the right. A Python `ur_rtde`
bridge reads the real URSim joint state and runs MuJoCo at 500 Hz.

## Current demo

- Official UR20 visual and kinematic descriptions.
- URSim actual joint positions mirrored into MuJoCo and Three.js at 500 Hz.
- Ground-mounted robot, dynamic box, and a 100 mm J6 cylinder contact body.
- J6 collision with the box and floor is always active; the wireframe is display-toggleable.
- Home commands one linear upward move without changing X/Y.
- Press commands only downward force mode; repeated button presses are serialized safely.
- A 12-second force plot records the resultant, world axes, command transitions, and p-stops.
- Contact above 220 N for 20 ms currently calls `ur_rtde.triggerProtectiveStop()` and labels that
  synthetic source explicitly. Organic URControl force-stop behavior is the next experiment.

This is simulation software, not a safety-rated control system.

## Run

```bash
docker compose up -d --build
npm install
npm run dev
```

Open <http://localhost:3000>. URSim can take several minutes to boot on Apple Silicon because
the `linux/amd64` image runs under emulation.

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
