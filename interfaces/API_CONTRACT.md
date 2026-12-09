# A/B/C shared contract candidate v1.0.0

**Status: candidate for joint review; A implementation is Mock + isolated ROS fake Action + real-readonly. No real task backend.** Copy this entire `interfaces/` folder to B and C or reference a single versioned repository; do not regenerate independent protocols. Freeze the reviewed commit and run contract tests before merging.

## Ownership and security

- C is the sole software task dispatcher in production design; B sends intent/recognition/answer events to C, never velocity or motor commands. C resolves `point_id` against its versioned map and sends numerical pose to A. A owns actual movement, action and safety authorization. A's current API does not grant physical authorization, ever. The existing legacy ROS authorization service is not secured by this HTTP service; keep it isolated and disabled. Before enabling any real backend, enforce source identity at the ROS/DDS boundary, exclusive command input, task lease + interlock inside the velocity/action executor, vendor control handoff and measured stop behavior.
- Dev server binds 127.0.0.1:8765, one process, no TLS or remote listening. C backend proxies requests for its web frontend; do not embed tokens in JavaScript. For development on separate PCs, each runs an identical mock locally. Production remote deployment requires TLS, authenticated service identities, network isolation and separate credentials. Do not expose 8765 publicly.
- Token roles: `operator` (writer + mock fault injection), `dispatcher` (writer), `observer` (read-only). B normally observer; C dispatcher. Tokens from `logs/g1_api_tokens.json`, private, never commit/share publicly. Role is the dev identity (one credential per role), not a multi-user authorization system. C manages end-user identity and permissions.
- Real-readonly API rejects all mutations, even `/v1/stop`: it is NOT an emergency stop. In physical emergencies use the manufacturer procedure and onsite supervisor. Software stop acknowledgment does not confirm physical stop.

## A endpoints (implemented)

OpenAPI JSON `robot_api.openapi.json` is the generated HTTP contract. `task_schema.json`, `task_result_schema.json`, `robot_status_schema.json`, `event_schema.json` are generated from Pydantic models. HTTP error envelope: `{"error":{"code":"BUSY","message":"..."}}`. See `error_codes.json`.

| Method | Path | Role | Semantics |
|---|---|---|---|
| GET | /health | public local | process health only |
| GET | /v1/status | all | session ID, backend, simulated flag, map, task, sensors, lock, UTC timestamp |
| POST | /v1/lease/acquire | writer | session_id, ttl_s 2..30; returns lease_id |
| POST | /v1/lease/heartbeat | lease owner | session_id, lease_id, ttl_s |
| POST | /v1/lease/release | lease owner | release and fail any active task |
| POST | /v1/tasks | lease owner | accept task (202); does not mean completed |
| GET | /v1/tasks/{task_id} | all | authoritative task state |
| POST | /v1/tasks/{task_id}/command | lease owner | pause, resume, cancel |
| POST | /v1/stop | writer | revoke software lease and lock; mock/offline only |
| GET | /v1/maps | all | synthetic version registry |
| GET | /v1/maps/{map_id}/{map_version} | all | synthetic occupancy grid |
| POST | /v1/maps/command | lease owner | start/stop mapping (simulated), save/load immutable synthetic version |
| POST | /v1/mock/event | operator | mock only: disconnect, obstacle, reconnect, clear |
| WS | /v1/events | all | first JSON {"token":"..."}, then status event snapshots at ~1 Hz |

## Task semantics

Use `Authorization: Bearer <token>` for HTTP. GET status first, then acquire a lease, send heartbeat at less than half TTL, submit one task, poll result or consume status snapshots, release lease when finished. `session_id` changes every restart; tasks/leases are memory-only and never auto-resume. Map versions are persistent synthetic SQLite records (separate mock/offline namespaces); active map resets to demo after restart. C stores business task history and maps separately. Use unique task_id; identical retry by same owner in same session returns existing result; different request with same ID is rejected. Do not blindly retry after a new session. `succeeded`, `failed`, `cancelled` terminal; `running`, `paused` nonterminal. Paused deadline continues; resume requires valid lease. An active task and mapping are mutually exclusive. Stop/disconnect/timeout/heartbeat expiry revoke lease; reconnect does not clear a fault. Operator can clear injected faults only in mock. Offline failures require stop and restart of isolated fake test session. Physical_motion_authorized and physical_stop_confirmed are always false. Mock is timer simulation; offline navigation uses a private NavigateToPose mock server only (domain 89 localhost), simulated map and action. Real-readonly telemetry is diagnostics only; unknowns are null/unknown, not simulated. Do not use synthetic maps/coordinates to navigate a real robot.

Example task body (use real returned session/lease in mock, demo coordinates only):

```json
{"api_version":"1.0.0","session_id":"SESSION","lease_id":"LEASE","task_id":"demo_001","task_type":"navigate","timeout_s":30,"payload":{"map_id":"demo","map_version":"1","frame_id":"map","pose":{"x":2.0,"y":2.0,"yaw":0.0}}}
```

Patrol payload replaces `pose` with `poses` list; action payload is `{"action_id":"wave"}` or `greet` (mock labels, not vendor IDs). x/y meters, yaw radians [-pi,pi], map frame; no `point_id` in A task payload because C resolves it first. Map grid data is row-major from lower-left, -1 unknown, 0 free, 100 occupied; sample grid is 20x20, 0.5 m resolution, origin [0,0,0]. C handles display conversion and waypoint/version association. Neither map geometry nor nominal progress is physical validation. WS snapshots are not durable event history; reconcile via GET task after reconnect.

## B/C contract candidate (not implemented in A)

`intelligence_api.candidate.json` defines candidate B endpoints; `intent_schema.candidate.json` defines B->C intent structure. B should emit `event_id`, UTC timestamp, `intent`, target point ID or action label, text if appropriate and confidence. C validates permission and resolves targets, calls A if appropriate, then uses B for TTS/QA. Do not send raw motor speed, arbitrary code, shell commands, credentials, or biometric samples in intent events. B's image/audio adapters and C's user/point/script databases are separate. For local speech controls such as pause, C decides actual action; never allow LLM output to grant a lease or arm hardware. B/C implementation and cross-repository tests are still pending team review.

## ROS and hardware adaptation boundary

Original `scripts/run_mapping.sh`, `scripts/run_nav.sh`, `src/patrol.py`, `src/velocity_bridge.py` and `src/velocity_worker.cpp` unchanged. Existing real motion safety lock remains. New API cannot launch them or write `/cmd_vel`. `ros_status.py` subscribes to selected topics and listens to TF, writes local atomic diagnostic snapshots. Topic names for optional image, IMU and LowState must be confirmed; no battery field fabricated. For real mapping/nav integration implement site-validated backend using actual map server/SLAM lifecycle and `/navigate_to_pose`, preserve cancel semantics, stop/disarm on uncertainty, check fresh actual scan/odom/TF. Real action labels must map to confirmed SDK capabilities, interlock with locomotion. G1 audio/video driver and deployment cannot be validated without actual device.
