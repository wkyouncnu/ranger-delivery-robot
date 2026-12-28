#!/usr/bin/env python3
"""cloud.pcd + maps/walkway.json -> walkway.pgm/.yaml (Nav2 정적 지도).
라이다 지도에서 0.2~1.8 m 높이에 있는 고정물과, 보도가 아닌 구역(잔디·차도)을 모두 막힘으로 칠한다."""
import json, os, sys, numpy as np, cv2
D, J = sys.argv[1], sys.argv[2]; j = json.load(open(J, encoding='utf-8')); raw = open(f'{D}/cloud.pcd', 'rb').read(); C = np.frombuffer(raw[raw.index(b'DATA binary\n')+12:], '<f4').reshape(-1, 3)
if 'walk' in j:
    R = .1; X0, Y0, X1, Y1 = -20, -40, 70, 55; W, H = int((X1-X0)/R), int((Y1-Y0)/R); m = np.zeros((H, W), 'u1')
    for x0, y0, x1, y1 in j['walk'].values(): m[int(round((y0-Y0)/R)):int(round((y1-Y0)/R)), int(round((x0-X0)/R)):int(round((x1-X0)/R))] = 254
else:                # 그림으로 만든 통행 구역 (충남대)
    R, X0, Y0, X1, Y1 = j['res'], j['x0'], j['y0'], j['x1'], j['y1']; m = cv2.imread(os.path.join(os.path.dirname(J), 'walkway_mask.png'), 0)[::-1].copy(); m[m > 0] = 254; H, W = m.shape
# 경사가 있어도 되도록 2 m 칸마다 바닥 높이를 구해 그 위 높이로 판단한다
g = 2.; a, b = ((C[:, 1]-Y0)/g).astype(int), ((C[:, 0]-X0)/g).astype(int); ok = (a >= 0) & (b >= 0) & (a < H*R/g) & (b < W*R/g); C, a, b = C[ok], a[ok], b[ok]; key = a*100000+b; o = np.lexsort((C[:, 2], key)); u, i0, n = np.unique(key[o], return_index=True, return_counts=True); G = np.zeros((int(H*R/g)+2, int(W*R/g)+2), 'f4')+np.nan; G[u//100000, u % 100000] = C[o[i0+n//50], 2]
inv = np.isnan(G); G[inv] = 0; w = cv2.blur((~inv).astype('f4'), (5, 5)); G = np.where(inv, cv2.blur(G, (5, 5))/np.maximum(w, 1e-6), G).astype('f4'); u, v = ((C[:, 0]-X0)/g-.5).astype('f4'), ((C[:, 1]-Y0)/g-.5).astype('f4'); N = len(u); pad = -N % 1000; hz = cv2.remap(G, np.r_[u, np.zeros(pad, 'f4')].reshape(-1, 1000), np.r_[v, np.zeros(pad, 'f4')].reshape(-1, 1000), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).ravel()[:N]
h = C[:, 2]-hz; c = C[(h > .3) & (h < 1.8)]; i = ((c[:, 1]-Y0)/R).astype(int); k = ((c[:, 0]-X0)/R).astype(int); ok = (i >= 0) & (i < H) & (k >= 0) & (k < W); cnt = np.zeros((H, W), int); np.add.at(cnt, (i[ok], k[ok]), 1)
occ = (cnt >= 3).astype('u1'); n, lab, st, _ = cv2.connectedComponentsWithStats(occ, connectivity=8); occ = np.isin(lab, [q for q in range(1, n) if st[q, 4] >= 2]); m[occ] = 0; cv2.imwrite(f'{D}/static.pgm', np.where(occ, 0, 254).astype('u1')[::-1])
cv2.imwrite(f'{D}/walkway.pgm', m[::-1]); open(f'{D}/walkway.yaml', 'w').write(f'image: walkway.pgm\nmode: trinary\nresolution: {R}\norigin: [{X0}, {Y0}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
print('free m2', (m > 0).sum()*R*R, 'occupied cells on walkway', int((occ & (m == 0)).sum()))
