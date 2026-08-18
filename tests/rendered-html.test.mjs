import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";

const root = new URL("../", import.meta.url);

test("ships the UR20 contact workbench controls and force history", async () => {
  const workbench = await readFile(new URL("app/workbench.tsx", root), "utf8");

  assert.match(workbench, /Official UR20 mesh/);
  assert.match(workbench, /send\("home"\)/);
  assert.match(workbench, /send\("press"\)/);
  assert.match(workbench, /AT HOME/);
  assert.match(workbench, /function ForceHistory/);
  assert.match(workbench, /P-STOP/);
  assert.match(workbench, /j6Collider\.visible = showCollidersRef\.current/);
  assert.doesNotMatch(workbench, /disabled=\{/);
});

test("keeps J6 contact and the p-stop filter global", async () => {
  const [physics, runtime, robot] = await Promise.all([
    readFile(new URL("bridge/app/physics.py", root), "utf8"),
    readFile(new URL("bridge/app/runtime.py", root), "utf8"),
    readFile(new URL("bridge/app/robot.py", root), "utf8"),
  ]);

  assert.match(physics, /J6_COLLIDER_RADIUS = 0\.05/);
  assert.match(physics, /mjtGeom\.mjGEOM_CYLINDER/);
  assert.doesNotMatch(physics, /set_contact_enabled/);
  assert.match(runtime, /CONTACT_FILTER_SECONDS = 0\.02/);
  assert.match(runtime, /physics\.contact_force > 220\.0/);
  assert.match(robot, /triggerProtectiveStop/);
  assert.match(robot, /isProgramRunning/);
  assert.match(robot, /stopL/);
});
