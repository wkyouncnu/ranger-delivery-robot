#!/usr/bin/env python3
"""SLAM 결과를 정답과 비교: eval_map.py <지도 폴더> <walkway.json>
궤적: 같은 시각의 정답 위치와 거리(정렬 없음, 출발점 일치) / 지도: 건물 벽 점과 실제 벽면 거리"""
import json, sys, numpy as np
D, J = sys.argv[1], json.load(open(sys.argv[2], encoding='utf-8')); T = np.load(f'{D}/track.npy')     # 추정 시각, 정답 시각, 정답 xyθ, 추정 xyθ
g = np.unique(T[:, 1], return_index=True)[1]; x, y = np.interp(T[:, 0], T[g, 1], T[g, 2]), np.interp(T[:, 0], T[g, 1], T[g, 3]); a = np.interp(T[:, 0], T[g, 1], np.unwrap(T[g, 4]))
e = np.hypot(T[:, 5]-x, T[:, 6]-y); da = np.degrees(np.abs(np.angle(np.exp(1j*(T[:, 7]-a))))); L = np.hypot(np.diff(x), np.diff(y)).sum()
raw = open(f'{D}/cloud.pcd', 'rb').read(); C = np.frombuffer(raw[raw.index(b'DATA binary\n')+12:], '<f4').reshape(-1, 3); c = C[(C[:, 2] > .5) & (C[:, 2] < 6)]; best = np.full(len(c), 9.)
if 'route' in J:       # 다각형 건물: 벽 선분까지 거리
    c = c[::7]; best = np.full(len(c), 9.)
    for _, p, *_ in J['buildings']:
        p = np.array(p)
        for q, r in zip(p, np.roll(p, -1, 0)):
            d = r-q; L = np.hypot(*d); s = ((c[:, :2]-q)@d)/L; k = (s > .5) & (s < L-.5); e1 = np.abs((c[:, 0]-q[0])*d[1]-(c[:, 1]-q[1])*d[0])/L; best = np.where(k, np.minimum(best, e1), best)
for _, x0, y0, x1, y1, h in (J['buildings'] if 'walk' in J else []):
    u, v = c[:, 0], c[:, 1]; ix, iy = (u > x0+1) & (u < x1-1), (v > y0+1) & (v < y1-1)
    for m, d in ((iy, np.abs(u-x0)), (iy, np.abs(u-x1)), (ix, np.abs(v-y0)), (ix, np.abs(v-y1))): best = np.where(m, np.minimum(best, d), best)
w = best[best < .8]; r = dict(distance=round(float(L), 1), ate_mean=round(float(e.mean()), 3), ate_rmse=round(float(np.sqrt((e**2).mean())), 3), ate_max=round(float(e.max()), 3), end_error=round(float(e[-1]), 3), yaw_mean=round(float(da.mean()), 2), z_max=round(float(np.abs((T[:, 9]-T[0, 9])-(np.interp(T[:, 0], T[g, 1], T[g, 8])-T[0, 8])).max()), 3) if T.shape[1] > 9 else None, points=len(C), wall_points=len(w), wall_mean=round(float(w.mean()), 3), wall_p95=round(float(np.percentile(w, 95)), 3))
json.dump(r, open(f'{D}/slam.json', 'w'), indent=1); print(r)
