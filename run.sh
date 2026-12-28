#!/bin/bash
# 자율주행 시험: bash run.sh <시나리오> <번호>    예) bash run.sh mixed 1  |  bash run.sh cnu 1
# 시나리오: clear static oncoming crossing blocked wait signal mixed sandwich cnu    화면 끄기: GUI=false RVIZ=false
# 미리 만든 지도 없이 달린다. 저장한 지도에 맞추는 방식과 비교하려면: bash map.sh 후 MAPLESS=false bash run.sh mixed 1
source "$(dirname "$(readlink -f "$0")")/env.sh"; N=${1:-mixed}; K=${2:-1}; R="$WS/results/${N}_$K"; mkdir -p "$R"; rm -f "$R/result.json"; C=campus; [ $N = cnu ] && C=cnu
ros2 run ranger_delivery_nav make_scenario.py $N $K "$R"; S=false; [ $N = signal ] && S=true; A=0,0,0; L=false; T=200
[ $C = cnu ] && { A=$(python3 -c "import json,sys;print('%.3f,%.3f,%.4f'%tuple(json.load(open(sys.argv[1]))['start']))" "$R/scene.json"); L=true; T=1500; }
X=(mapless:=${MAPLESS:-true}); [ "${MAPLESS:-true}" = false ] && { [ -f "$MAP/$C/cloud.pcd" ] || { echo "지도가 없습니다. 먼저: bash map.sh $C"; exit 1; }; X+=(map:="$MAP/$C"); }
bring mode:=nav world:="$R/scene.sdf" start:=$A large:=$L gui:=${GUI:-true} rviz:=${RVIZ:-true} baselines:=${BASE:-false} signal:=$S scene:="$R/scene.json" "${X[@]}"
ros2 run ranger_delivery_nav run_scenario.py "$R/scene.json" "$R" $T; echo "결과: $R/result.json"
