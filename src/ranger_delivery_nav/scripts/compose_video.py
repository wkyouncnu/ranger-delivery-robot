#!/usr/bin/env python3
"""Gazebo(왼쪽)와 RViz(오른쪽) 녹화를 시뮬레이션 시각으로 맞춰 1920x1080 영상으로 합친다.
compose_video.py <녹화 폴더> <출력.mp4> [배속] [구간]     구간 예: -2:60,120:180 (출발 시각 기준 초, 생략하면 전체)"""
import json, os, sys, numpy as np, cv2
from PIL import Image, ImageDraw, ImageFont
D, OUT = sys.argv[1:3]; SP = float(sys.argv[3]) if len(sys.argv) > 3 else 2.; r = json.load(open(f'{D}/result.json')); sc = json.load(open(f'{D}/scene.json')); L = np.load(f'{D}/log.npz')['log']
F = next(f for f in ('/mnt/c/Windows/Fonts/malgunbd.ttf', '/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf') if os.path.exists(f)); ft = lambda s: ImageFont.truetype(F, s); f1, f2, f3, f4 = ft(34), ft(22), ft(30), ft(18)
CW, CH = 960, 900; a = np.memmap(f'{D}/chase.rgb', 'u1', 'r'); ct = np.load(f'{D}/chase_t.npy'); ct = ct[:len(a)//(CW*CH*3)]; W, H = map(int, open(f'{D}/rviz_size.txt').read().split()); b = np.memmap(f'{D}/rviz.rgb', 'u1', 'r'); rt = np.load(f'{D}/rviz_t.npy'); rt = rt[:len(b)//(W*H*3)]
loc = np.load(f'{D}/localization.npy'); t0 = L[-1, 0]-2-r['time']; seg = [tuple(map(float, q.split(':'))) for q in sys.argv[4].split(',')] if len(sys.argv) > 4 else [(-2, r['time']+1.5)]
path = np.r_[0, np.cumsum(np.hypot(np.diff(L[:, 1]), np.diff(L[:, 2])))]; end = np.interp(t0+r['time'], L[:, 0], path); INK = (11, 27, 58)
base = Image.new('RGB', (1920, 1080), INK); d = ImageDraw.Draw(base); d.text((28, 12), sc['title'], font=f1, fill=(255, 255, 255)); d.text((1892, 20), f'미리 만든 지도 없음  ·  {SP:g}배속  ·  시뮬레이션', font=f2, fill=(160, 190, 230), anchor='ra')
K = ['속도', '남은 거리', '위치 오차', '가까운 사람', '가까운 차', '판단']; X = [40, 330, 640, 950, 1270, 1580]; [d.text((x, 982), k, font=f4, fill=(150, 178, 216)) for x, k in zip(X, K)]
d = ImageDraw.Draw(base); base = np.array(base); v = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*'mp4v'), 30, (1920, 1080)); n = 0
for s0, s1 in seg:
    for t in np.arange(t0+s0, min(t0+s1, ct[-1], rt[-1]), SP/30):
        i, j = max(0, np.searchsorted(ct, t)-1), max(0, np.searchsorted(rt, t)-1); m = base.copy(); m[70:970, :960] = a[i*CW*CH*3:(i+1)*CW*CH*3].reshape(CH, CW, 3)
        q = np.asarray(b[j*W*H*3:(j+1)*W*H*3]).reshape(H, W, 3)[56:H-29, 16:W-16]; m[70:970, 960:] = cv2.resize(q, (960, 900), interpolation=cv2.INTER_AREA); m[70:970, 958:962] = INK
        k = L[min(len(L)-1, np.searchsorted(L[:, 0], t))]; g = Image.fromarray(m); d = ImageDraw.Draw(g)
        for x, s in ((14, 'Gazebo: 실제 상황'), (974, 'RViz: 로봇이 보고 판단한 것')): bb = d.textbbox((x+10, 84), s, font=f2); d.rectangle((bb[0]-10, bb[1]-7, bb[2]+10, bb[3]+7), fill=INK); d.text((x+10, 84), s, font=f2, fill=(255, 255, 255))
        h = loc[min(len(loc)-1, np.searchsorted(loc[:, 0], t))]; e = np.hypot(h[1]-h[4], h[2]-h[5]) if t >= loc[0, 0] else np.nan; car = k[11] if len(k) > 11 else 99; still = k[4] < .05
        st = '출발 준비' if t < t0 else '도착' if t > t0+r['time']-.3 else {1: '정지', 2: '감속', 3: '감속'}.get(int(k[10]), '주행')
        if t0+1.5 < t < t0+r['time']-1 and still: st = '신호 대기' if sc.get('signal') and 23 < k[1] < 25.2 else '차 보내는 중' if car < 45 and k[6] > 2 else '사람 보내는 중' if k[6] < 6 else '정지'
        c = (110, 230, 150) if st == '도착' else (255, 255, 255) if st in ('주행', '출발 준비') else (245, 185, 60) if st == '감속' else (255, 120, 95)
        for x, s, u in zip(X, (f'{k[4]:.2f} m/s', f'{max(0, end-np.interp(t, L[:, 0], path)):.0f} m', '-' if np.isnan(e) else f'{e*100:.0f} cm', f'{max(0, k[6]):.1f} m' if k[6] < 20 else '없음', f'{max(0, car):.1f} m' if car < 40 else '없음', st), range(6)): d.text((x, 1008), s, font=f3, fill=c if u == 5 else (255, 255, 255))
        v.write(np.array(g)[:, :, ::-1]); n += 1
v.release(); print('ok', OUT, n, 'frames', len(ct), len(rt))
