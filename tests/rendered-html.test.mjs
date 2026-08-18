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

test("streams MuJoCo contact through URControl instead of requesting a stop", async () => {
  const [physics, runtime, robot, externalFt, torqueProbe, jointDynamics, hook] = await Promise.all([
    readFile(new URL("bridge/app/physics.py", root), "utf8"),
    readFile(new URL("bridge/app/runtime.py", root), "utf8"),
    readFile(new URL("bridge/app/robot.py", root), "utf8"),
    readFile(new URL("bridge/app/external_ft.py", root), "utf8"),
    readFile(new URL("bridge/app/torque_probe.py", root), "utf8"),
    readFile(new URL("bridge/app/joint_dynamics.py", root), "utf8"),
    readFile(new URL("ursim_patch/urcontrol_contact_hook.c", root), "utf8"),
  ]);

  assert.match(physics, /J6_COLLIDER_RADIUS = 0\.05/);
  assert.match(physics, /CONTACT_TIME_CONSTANT = 0\.025/);
  assert.match(physics, /WRENCH_FILTER_TIME_CONSTANT = 0\.006/);
  assert.match(physics, /mjtGeom\.mjGEOM_CYLINDER/);
  assert.doesNotMatch(physics, /set_contact_enabled/);
  assert.match(runtime, /set_external_wrench\(measured_wrench\)/);
  assert.match(runtime, /HOME_Z = 0\.41/);
  assert.doesNotMatch(runtime, /contact_force > 220\.0/);
  assert.doesNotMatch(robot, /triggerProtectiveStop/);
  assert.match(robot, /FLAG_NO_EXT_FT/);
  assert.match(robot, /forceModeSetDamping\(0\.65\)/);
  assert.match(robot, /stopScript\(\)/);
  assert.match(robot, /dashboard\.powerOn\(\)/);
  assert.match(robot, /dashboard\.brakeRelease\(\)/);
  assert.match(externalFt, /external_force_torque/);
  assert.match(externalFt, /frequency=self\.frequency/);
  assert.match(robot, /isProgramRunning/);
  assert.match(robot, /stopL/);
  assert.match(physics, /joint_torques_for_wrench/);
  assert.match(torqueProbe, /directTorque/);
  assert.match(torqueProbe, /collision_detection_ratio/);
  assert.match(torqueProbe, /locked to URSim/);
  assert.match(jointDynamics, /joint_torque \/ TORQUE_PER_AMP/);
  assert.match(jointDynamics, /time\.monotonic_ns/);
  assert.match(hook, /REAL_ROBOT_DEVICE_SIM_VPTR/);
  assert.match(hook, /CONTACT_COUPLING_STALE_NS/);
  assert.doesNotMatch(hook, /protective.*stop/i);
  assert.match(runtime, /command latched off \(no automatic retry\)/);
});
