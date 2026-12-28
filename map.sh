#!/bin/bash
# (선택) 저장한 지도 방식과 비교할 때만 필요. 기본 자율주행은 지도 없이 달린다
# 지도 만들기: bash map.sh (기본 코스 179 m, 약 5분)  |  bash map.sh cnu (충남대 702 m, 약 15분)
source "$(dirname "$(readlink -f "$0")")/env.sh"; C=${1:-campus}; M="$MAP/$C"; mkdir -p "$M"
if [ $C = cnu ]; then J="$NAV/maps/cnu/route.json"; cp "$J" "$NAV/maps/cnu/walkway_mask.png" "$M/"; bring mode:=map gui:=${GUI:-false} world:="$NAV/worlds/cnu.sdf" start:=$(start_of "$J"); ros2 run ranger_delivery_nav drive_route.py "$M" "$J"
else J="$NAV/maps/walkway.json"; bring mode:=map gui:=${GUI:-false}; ros2 run ranger_delivery_nav drive_route.py "$M"; fi
ros2 run ranger_delivery_nav make_navmap.py "$M" "$J" && ros2 run ranger_delivery_nav eval_map.py "$M" "$J"
