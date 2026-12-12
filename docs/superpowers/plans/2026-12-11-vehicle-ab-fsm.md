# Vehicle A/B real hardware implementation record

The initial predictive-FSM plan was superseded by the user's explicit request:
preserve the original stopping decisions. The current checkout implements the
following scope:

- [x] Rename A to vehicle_a, restore complete radar source/cfg, retain UDP monitor.
- [x] Report first-sample-aligned world x/y/yaw and body/world velocities.
- [x] Preserve raw odom x as the original control coordinate.
- [x] Preserve original timeout, goal, region/activity, filtering and immediate
  release rules; state labels only describe those rules.
- [x] Relay exactly the controller's state and command; validate packets and
  reject duplicate/old sequences without refreshing freshness.
- [x] Update startup and protocol documents to reflect this distinction.
- [x] Verify 47 tests and 2,352 original-control-loop parity cases.

Local checkout: C:\ti\eecs149-v2v-safety, feature/radar-vehicle-b-fsm.
Changes are local and staged; Git author identity is not configured.
No automatic steering, ROS/physical run, remote commit or push was performed.
