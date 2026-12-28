WS=${RWS:-$HOME/ranger_delivery_ws}; MAP=${MAP:-$WS/map}
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
grep -qi microsoft /proc/version && export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA   # WSL에서 그래픽 카드 사용
export GZ_SIM_RESOURCE_PATH="$WS/install/ranger_mini_sim/share:$WS/install/ranger_delivery_nav/share:$WS/install/livox_gz_sim/share:$GZ_SIM_RESOURCE_PATH"
NAV="$WS/install/ranger_delivery_nav/share/ranger_delivery_nav"; cd ~     # WSL: /mnt/c 아래에서 시작하면 Gazebo가 멈춘다
bring() { setsid ros2 launch ranger_delivery_nav bringup.launch.py "$@" > "$WS/launch.log" 2>&1 & P=$!; trap 'kill -INT -$P 2>/dev/null; sleep 3; kill -9 -$P 2>/dev/null' EXIT; sleep 6; }
start_of() { python3 -c "import json,math,sys;R=json.load(open(sys.argv[1]))['route'];print('%.3f,%.3f,%.4f'%(R[0][0],R[0][1],math.atan2(R[3][1]-R[0][1],R[3][0]-R[0][0])))" "$1"; }
