#!/usr/bin/env bash
set -e -o pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
[[ -f /opt/ros/humble/setup.bash ]] || { echo 'ROS2 Humble missing'; exit 1; }
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y git cmake build-essential unzip libboost-program-options-dev libyaml-cpp-dev python3-yaml python3-colcon-common-extensions ros-humble-rmw-cyclonedds-cpp ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan ros-humble-tf2-ros ros-humble-rviz2 ros-humble-robot-state-publisher ros-humble-teleop-twist-keyboard ros-humble-rosidl-generator-dds-idl
mkdir -p vendor
CACHE='/mnt/d/A VAM/G1_Real_Downloads'; mkdir -p "$CACHE"
fetch(){
 local repo=$1 branch=$2 dir="vendor/$1" archive="$CACHE/$1-$2.zip"
 if [[ -f "$dir/CMakeLists.txt" || -f "$dir/README.md" ]]; then return; fi
 if [[ -f "$archive" ]]; then
   unzip -q "$archive" -d vendor
   mv "vendor/$repo-$branch" "$dir"
 else
   git -c http.version=HTTP/1.1 clone --depth 1 --branch "$branch" "https://github.com/unitreerobotics/$repo.git" "$dir" || { echo "Download https://github.com/unitreerobotics/$repo/archive/refs/heads/$branch.zip to $archive and retry"; return 1; }
 fi
}
fetch unitree_sdk2 main
fetch unitree_ros2 master
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2 --target g1_probe g1_velocity_worker g1_loco_client g1_audio_client_example g1_arm_action_example
cd vendor/unitree_ros2/cyclonedds_ws
colcon build --parallel-workers 2 --packages-select $(colcon list --names-only | grep -E '^unitree_(api|go|hg)$' | xargs)
cd "$ROOT"
mkdir -p logs
for repo in unitree_sdk2 unitree_ros2; do git -C "vendor/$repo" rev-parse HEAD 2>/dev/null || echo "$repo: ZIP source"; done | tee logs/sdk_versions.txt
python3 -m py_compile src/velocity_bridge.py src/patrol.py
printf 'PASS: SDK and ROS message build completed; hardware not tested\n'
