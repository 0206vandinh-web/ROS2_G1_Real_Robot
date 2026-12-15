G1 full information RViz integration candidate (ROS2 Humble / real domain 0)
Install only under ~/A3/G1_Real_Robot/private/g1_full_rviz. Do not replace existing project files.
Restore Windows WLAN dual IPv4 as previously tested. Verify address uniqueness and network permission.
Run from project directory: bash private/g1_full_rviz/run.sh network
Then probe, odom, scan, model, rviz odom in terminals 2--6 respectively.
Other commands: inspect, check, rviz lidar, rviz model, mapping, save, all.
Stop running instances before using all or restarting nodes. No motion control is published.

settings.yaml intentionally locks robot model and mapping until the hardware variant, PR mode,
URDF joint map, mesh files, reference frame conventions and physical transforms are verified.
Do not infer physical DOF from motor_state array length. Do not enter identity transforms by default.
The shipped mapping is a candidate for official unlocked 29DOF PR-mode body joints only.
The original sensor data and firmware are not modified. In preview mode the relay can translate
both cloud and odometry stamps by one measured common offset, preserving their relative times;
this is not clock synchronization and is not permitted for SLAM. LowState has no ROS header;
converted JointState and IMU use receipt time, so sensor acquisition synchronization is unverified.
For IMU frame alignment, verify mounting and set frame/transform only with real information.
Scan defaults are sensor-frame display parameters, not validated SLAM projection or sensor specs.
Mapping requires a verified horizontal scan with correct sensor origin and stable relative planar
base/laser geometry (humanoid body/waist motion can invalidate the usual 2D SLAM assumption).
Set clock_mode raw only after native robot/WSL timestamps are stable. Re-probe and restart nodes
whenever settings, clock, robot firmware/boot or network changes. Check all sources over time.
Only enable mapping after a physical safety check and stationary + low-speed pose/scan verification;
original remote controls motion, do not start Nav2/controllers or use any ROS motion API.
Software preflight is not a safety certification. Map save uses local /g1_viz/map.

Validated in authoring environment: shell and Python syntax, YAML parsing, RViz config generation.
Not run on user's WSL/ROS/G1, so runtime behavior and package version compatibility remain untested.
