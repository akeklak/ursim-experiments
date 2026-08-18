# UR20 contact bridge

The Python bridge has three jobs:

1. Receive URSim `actual_q`, TCP pose, robot mode, and safety state through `ur_rtde`.
2. Apply those six joints to the official UR20 MuJoCo model and step floor/box/J6 contact at
   500 Hz.
3. Serialize Home, Press, Slide, and Stop commands while publishing 60 Hz browser telemetry.

J6 is a 100 mm-diameter cylinder that always collides with the box and ground. Contact forces are
filtered for 20 ms. The committed demo uses `triggerProtectiveStop()` after sustained 220 N
contact; the UI calls out that fallback rather than presenting it as organic URControl behavior.

URControl terminates its uploaded RTDE script after a p-stop. The bridge marks that control
connection stale, re-uploads the script after the operator unlocks the stop, and queues Home so
the arm can move upward without repeatedly stopping on the same latched contact episode.
