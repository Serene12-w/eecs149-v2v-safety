# JSON / UDP protocol version 1

One UTF-8 JSON object per UDP datagram, maximum encoded size 60000 bytes.
No authentication, encryption or delivery guarantee is provided. A run ID
prevents accidental cross-run mixing; it is not an authentication credential.

```json
{
  "version": 1,
  "session_id": "trial-1",
  "sequence": 0,
  "timestamp": 0.0,
  "observations": [
    {
      "timestamp": 0.0,
      "track_id": "ped-1",
      "frame_id": "radar_a",
      "x": 1.2,
      "y": -2.0,
      "vx": 0.5,
      "vy": 0.8,
      "pose": null,
      "activity": null,
      "confidence": null
    }
  ]
}
```

All listed fields are required, including nullable fields; unknown fields and
versions are rejected. Numeric fields must be finite JSON numbers, excluding
booleans. Sequence is a nonnegative integer; session and track IDs are nonempty
strings. Frame is `radar_a`, `world`, or `robot_b` (the current B runtime supports
only the first two). Timestamp is a nonnegative acquisition/snapshot time in
seconds since shared run start; every observation must match the snapshot time.
Track IDs must be unique within a snapshot (maximum 100 tracks).

Each packet is a full scene snapshot. `observations: []` explicitly means a fresh
clear scene. A track omitted from the next accepted snapshot is removed.
Producers must not send an empty snapshot to represent sensor failure; silence
will expire the previous snapshot and force a stop.

`pose: null` means unavailable; otherwise it is a list of finite `[x,y]` joints
in meters in the observation's frame. Joint ordering requires a future agreed
skeleton specification before real pose inference is integrated. `activity: null`
means unknown; confidence must then be null. Known activity is a nonempty string
with confidence either null or a finite probability in [0,1]. Synthetic labels,
if added, should be visibly prefixed `mock:`. Current mock outputs are all null.

Receiver is pinned to a session ID. It accepts only snapshots with age between
0 and 0.5 seconds inclusive (1ns tolerance at the maximum age for floating-point
arithmetic), strictly increasing sequence and strictly increasing
timestamp. Duplicate, out-of-order, future, wrong-session, stale and malformed
packets increment the rejection counter and do not overwrite the latest valid
snapshot. Gaps are allowed. Freshness is rechecked on every controller tick, even
when no packet arrives. A bad packet does not immediately invalidate an otherwise
fresh valid snapshot. Sender restarts require a new receiver/session; no silent
sequence reset is accepted.

`MessageAuthenticator.seal(payload)` and `verify_and_open(envelope)` are extension
points for a future real authenticated protocol. No implementation, dummy
verification or authentication claim exists in this version. UDP transport only
handles bytes and can later carry an authenticated envelope.
