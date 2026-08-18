# URSim collision-coupling approaches

The current MuJoCo/URSim experiment established that URControl receives the injected external TCP wrench, but URSim's native collision observer does not react to it. During a roughly 401 N contact, `actual_TCP_force` followed the injected wrench while `collision_detection_ratio` remained `0`.

| Approach | Observed/expected result | Honest classification |
| --- | --- | --- |
| Modify `ur_rtde`'s URScript | A controller-side thread can call `protective_stop()` | A real URControl stop, but scripted; rejected for this experiment |
| Drop the external F/T stream | Observed C207 fieldbus-disconnected protective stop | Controller-generated fault with the wrong semantics; rejected |
| Inject external TCP F/T | Observed about 401 N in `actual_TCP_force`; collision ratio stayed `0` | Useful for force mode, not the simulated collision observer |
| `directTorque()` through `ur_rtde` | Command accepted; no URSim motion and observer ratios stayed `0` | Documented URSim torque-mode limitation |
| Patch `URControl`'s live `RealRobotDeviceSim` | Implemented 500 Hz encoder/velocity/current coupling. The stock simulator fields changed in-cycle. Small current and encoder residual probes still left both observer ratios at `0`. A long force-mode run reached a native C204A2 position/velocity sanity stop, but only after a now-removed RTDE re-upload loop, so it is not counted as a clean collision-stop success. | Deepest working URSim-only coupling; native collision observer still unproven |
| Re-enable the simulated collision observer in `URControl` | Patch the simulation-mode branch that hard-zeros/bypasses observer outputs | Next unsupported binary experiment |
| Emulate physical joint hardware | Run URControl outside `-r` and supply robot-bus feedback | Potentially closest to native collision behavior, but undocumented and substantial |
| Use a physical UR20 or vendor HIL | Exercise the native joint-current collision observer | Supported validation path |

## Current investigation target

We are investigating the `URControl` binary path, strictly in URSim's simulated mode. Any resulting launcher or patch must:

- verify that the target is the expected URSim binary and version before changing anything;
- refuse non-simulated or physical-controller targets;
- preserve the original binary and provide a deterministic rollback path;
- distinguish experimental native-observer coupling from the existing scripted-stop demo;
- never be presented as validation of the certified physical-robot safety system.

The live binary map, trace recipe, patch design, startup recovery, and rollback
procedure are maintained in
[`ursim-urcontrol-patch-notes.md`](./ursim-urcontrol-patch-notes.md).

## References

- [Universal Robots RTDE field reference](https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html)
- [Universal Robots external F/T input](https://www.universal-robots.com/manuals/EN/HTML/SW5_19/Content/prod-scriptmanual/G5/ft_rtde_input_enable.htm)
- [Universal Robots torque-control example](https://docs.universal-robots.com/Universal_Robots_ROS_Documentation/rolling/doc/ur_client_library/doc/examples/direct_torque_control.html)
