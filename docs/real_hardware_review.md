# Real hardware review (2026-12-11)

Reviewed GitHub main 7f39c53. The latest user requirement preserves the
original stopping decisions; the earlier predictive FSM changes were removed.

Changes retained:

- hardware renamed vehicle_a; complete local radar filter restored because
  the uploaded file ended before process(); the used cfg and tests included.
- Compiled Python caches removed and ignored.
- Controller status and published velocity now share one decision snapshot;
  relay no longer listens to /cmd_vel while commands go to /commands/velocity.
- World x/y/yaw and body/world velocity feedback share one initial pose
  transform. This telemetry does not alter raw odom x used for original control.
- Goal/remaining status reflects raw-x control rather than claiming completion
  from Euclidean distance.
- Malformed radar/status messages are rejected; callback failures no longer
  arise from missing pos/seq keys. Duplicate relay/controller sequences do
  not refresh freshness. A displays stale controller data explicitly.

Stopping behavior intentionally retained from the original:

- Radar timeout 0.5 s and raw odom x >= 2.50 m stop.
- Open crossing rectangle 1.50 < x < 2.40, |y| < 0.75.
- STARTING or ACCELERATING inside the region stops; other occupancy yields
  using min(0.15,0.4*distance) and the original 0.05 m tolerance.
- Clear region immediately restores 0.30 m/s.
- Existing LOST/EXITED/tentative and near-robot filters remain.
- No additional prediction, occupancy memory, odom watchdog, goal latch,
  radar restart latch or recovery delay controls velocity.

Known properties of that preserved policy: LOST or disappearance may restore
cruise; proximity-only self filtering can also exclude nearby people; old odom
does not itself trigger a stop. These are recorded observations, not silently
changed behavior.

Verification: 47 offline tests pass (A 26, B 21). A batch executed the original
GitHub control_loop on 2,352 combinations and compared its speed with the
restored policy; every result matched. ROS adapters were checked using
substituted ROS interfaces and real localhost UDP.

No ROS installation or physical Kobuki was used on Windows. Actual driver
topics, network timing, raw odom origin alignment, slip and stopping response
remain hardware checks. The added world pose is telemetry; it does not enable
automatic lateral correction.
