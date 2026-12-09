# A integration extension — before hardware arrival

Baseline: cb72de2 user reported 19/19 safety units, 8/8 offline regression. This extension adds files only; never changes legacy safety/SDK/SLAM/Nav2 scripts or lock. No driver downloads or system backup. Python API dependencies go in `.venv/g1_api`, ROS stays on `/usr/bin/python3`. Maps, tokens, telemetry and runtime state are under ignored `logs/`.

## Install and verify

From repo root in Ubuntu:

```bash
bash scripts/setup_integration.sh
bash scripts/preflight_integration.sh
```

If `venv` missing, install `python3-venv` with apt. If network fails, retry setup; pip caches downloads. No large models or drivers. Core tests can run without installing API deps:

```bash
/usr/bin/python3 -m unittest discover -s tests -p 'test_integration_core.py' -v
```

## Local API demo (no ROS or robot)

Terminal 1: `bash scripts/run_integration.sh mock`

Terminal 2: `.venv/g1_api/bin/python -m integration.g1_robot_api.demo_client --mode mock`

`http://127.0.0.1:8765/docs` and `/openapi.json` (local only). C uses dispatcher token, B read-only observer token, operator is developer. Read local token file only when needed, never send to ChatGPT or commit it. Ctrl+C terminal 1 shuts down demo and releases software lease. All tasks simulated. Sample maps have synthetic=true. No physical stop/arm confirmed.

## ROS offline bridge demo (three terminals; disconnect robot)

Terminal 1: `bash scripts/run_integration_ros.sh mock-server`

Terminal 2: `bash scripts/run_integration.sh offline`

Terminal 3: `.venv/g1_api/bin/python -m integration.g1_robot_api.demo_client --mode offline`

All use domain 89 localhost-only, private action `/g1_prearrival_mock/navigate_to_pose`; actual rclpy Action goal/cancel terminal status, fake Nav2 server, no `/cmd_vel` or hardware SDK. Demo verifies a navigation, simulated action, and patrol cancellation. Stop API then server with Ctrl+C. If failure retain logs, do not bypass cancellation or run live Nav2. Actual planner, SLAM and physical movement remain unverified.

Optional terminal: `bash scripts/run_integration_ros.sh status-offline` writes a local read-only diagnostic snapshot. Without external synthetic topics fields remain unknown. For hardware arrival, use confirmed real NIC and optional actual topics, e.g. `bash scripts/run_integration_ros.sh status-real "$NIC"` then `bash scripts/run_integration.sh real-readonly` in separate terminal. No mutation allowed, no physical stop. Use approved actual hardware labels with `--image`, `--imu`, `--lowstate`, `--scan`, `--odom`; no automatic guesses. Ensure one telemetry writer. Read status diagnostics, not motion readiness.

## Original regression

```bash
G1_PREFLIGHT_NO_BACKUP=1 bash scripts/g1_preflight.sh --robot-disconnected
```

Do not run other ROS tests at the same time. No source backup. The original 19 tests are included in `preflight_integration.sh`, full 8/8 regression is separate.

## Hand-off and remaining work

Give B and C the whole `interfaces/` folder and this document. C resolves point IDs and owns business state, B submits intent events and provides TTS/QA/vision. A exposes a working local mock service. Agree contract version, commit and test with their actual clients. A/B/C separate processes and dependencies; one robot, one physical controller. Candidate deployment file does not enable real execution. On real hardware, confirm actual SDK and sensor data, implement live navigation/map/actions backend and bind lease authorization to existing motion executor, security including direct ROS command channels, stop/cancel/remote handoff, raw state/battery/audio/JointState adaptation, actual map persistence/updates, lifecycle and deployment. Do NOT change safety_candidate lock until supervised acceptance. This extension does not claim those real capabilities are operational.
