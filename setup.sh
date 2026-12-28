#!/bin/bash
# Ubuntu 24.04 + ROS 2 Jazzy 에서 한 번만 실행: bash setup.sh
set -e
HERE=$(cd "$(dirname "$0")" && pwd); WS=${RWS:-$HOME/ranger_delivery_ws}
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy가 필요합니다: https://docs.ros.org/en/jazzy/Installation.html"; exit 1; }
source /opt/ros/jazzy/setup.bash
need=(); for p in ros_gz_sim ros_gz_bridge xacro robot_state_publisher rviz2 robot_localization nav2_bringup nav2_mppi_controller nav2_smac_planner pcl_ros pcl_conversions tf2_eigen; do ros2 pkg prefix $p >/dev/null 2>&1 || need+=($p); done
[ ${#need[@]} -eq 0 ] || { echo "빠진 패키지: ${need[*]}"; echo "먼저 설치: sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-robot-localization ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-pcl-ros ros-jazzy-pcl-conversions ros-jazzy-tf2-eigen python3-opencv python3-pil python3-yaml python3-scipy fonts-nanum rsync"; exit 1; }
mkdir -p "$WS/src" "$WS/ref"; cd "$WS/ref"
# 외부 저장소는 내려받기만 하고 이 저장소에는 넣지 않는다 (라이선스는 각 저장소를 따른다)
[ -d livox_gz_sim ] || git clone -q --depth 1 https://github.com/mathaimp/livox_gz_sim.git
[ -d FAST_LIO ] || git clone -q --depth 1 -b ROS2 --recursive --shallow-submodules https://github.com/hku-mars/FAST_LIO.git
[ -d agx ] || { git clone -q --depth 1 --filter=blob:none --sparse https://github.com/agilexrobotics/ugv_gazebo_sim.git agx; (cd agx && git sparse-checkout set ranger_mini/ranger_mini_v3); }
sed -i 's/-std=c++14/-std=c++17/g; s/CMAKE_CXX_STANDARD 14/CMAKE_CXX_STANDARD 17/' FAST_LIO/CMakeLists.txt   # Jazzy 헤더는 C++17 필요
for p in ranger_mini_sim livox_ros_driver2 ranger_delivery_nav; do rsync -a "$HERE/src/$p/" "$WS/src/$p/"; done
ln -sfn "$WS/ref/livox_gz_sim" "$WS/src/livox_gz_sim"; ln -sfn "$WS/ref/FAST_LIO" "$WS/src/FAST_LIO"
cp agx/ranger_mini/ranger_mini_v3/meshes/*.dae "$WS/src/ranger_mini_sim/meshes/"
A="$WS/src/ranger_delivery_nav/meshes/actor"; mkdir -p "$A"   # 걷는 사람 모델: Mingfei/actor, CC BY 4.0
for f in walk stand; do [ -s "$A/$f.dae" ] || curl -fsSL -o "$A/$f.dae" "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/$f.dae"; done
N="$WS/src/ranger_delivery_nav"; python3 "$N/scripts/make_people.py" "$A"; python3 "$N/scripts/make_campus.py" "$N"; python3 "$N/scripts/make_cnu.py" "$N"   # 월드 메시는 여기서 만든다
 python3 "$WS/src/ranger_delivery_nav/scripts/make_rviz.py" "$WS/src/ranger_delivery_nav"
cd "$WS"; colcon build --base-paths src --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
echo "완료. 다음: bash run.sh mixed 1 (자율주행)"
