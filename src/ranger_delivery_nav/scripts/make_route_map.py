#!/usr/bin/env python3
"""길 안내 지도: 공개 지도의 보도 구역만 칠한 그림 (라이다 지도 아님). make_route_map.py <출력 폴더> <walkway.json | route.json>
건물·나무·사람·차는 들어 있지 않고 모두 주행 중 라이다로 찾는다."""
import json, os, sys, cv2, numpy as np
D, J = sys.argv[1], sys.argv[2]; os.makedirs(D, exist_ok=True); j = json.load(open(J, encoding='utf-8')); R = .1
if 'walk' in j:
    X0, Y0, X1, Y1 = -20, -40, 70, 55; m = np.zeros((int((Y1-Y0)/R), int((X1-X0)/R)), 'u1')
    for x0, y0, x1, y1 in j['walk'].values(): m[int(round((y0-Y0)/R)):int(round((y1-Y0)/R)), int(round((x0-X0)/R)):int(round((x1-X0)/R))] = 254
    m = m[::-1]; x0, y0, x1, y1 = j['road']; r = np.zeros_like(m); r[int((y0-Y0)/R) if y0 > Y0 else 0:int((y1-Y0)/R), int((x0-X0)/R):int((x1-X0)/R)] = 255; r = r[::-1].copy(); r[m > 0] = 0; cv2.imwrite(f'{D}/road.png', r)      # 차도 (횡단보도 제외)
else: X0, Y0 = j['x0'], j['y0']; m = cv2.imread(os.path.join(os.path.dirname(J), 'walkway_mask.png'), 0); m[m > 0] = 254; cv2.imwrite(f'{D}/road.png', cv2.imread(os.path.join(os.path.dirname(J), 'road.png'), 0))
cv2.imwrite(f'{D}/walkway.png', m); open(f'{D}/walkway.yaml', 'w').write(f'image: walkway.png\nmode: trinary\nresolution: {R}\norigin: [{X0}, {Y0}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'); print(m.shape)
