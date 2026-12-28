#!/usr/bin/env python3
"""충남대 공과대학 3호관 -> 중앙도서관 월드. 건물 윤곽·길은 OpenStreetMap, 높낮이는 공개 고도 자료를 매끈하게 다듬어 사용.
data/cnu_map.json -> meshes/cnu/*, worlds/cnu.sdf, maps/cnu/walkway_mask.png, maps/cnu/route.json
좌표: 원점 = 공과대학 3호관, x 동쪽, y 북쪽 [m]"""
import json, math, os, sys, cv2, numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates
from PIL import Image, ImageDraw, ImageFont
P = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'); M = f'{P}/meshes/cnu'; [os.makedirs(d, exist_ok=True) for d in (M, f'{P}/worlds', f'{P}/maps/cnu')]
J = json.load(open(f'{P}/data/cnu_map.json', encoding='utf-8')); X0, Y0, X1, Y1 = -230, -76, 154, 628; RES = .04; T = 64; rng = np.random.default_rng(5); F = J['features']
ALLEY = 1282366062      # 공대 3호관 앞 골목: 차와 사람이 함께 다니는 길. 로봇은 건물 쪽(남쪽) 가장자리만 쓴다
F.append(dict(id=-1, kind='highway', sub='footway', foot='crossing', name=None, lv=None, area=None, w=None, lanes=None, surf=None, p=[[-28.6, 38.4], [-38.6, 37.7]]))      # 골목을 가로지르는 주차장 길의 횡단보도
# --- 높이: 30 m급 위성 고도의 요철(건물·나무)을 지우려고 넓게 다듬는다
D = J['dem']; Zd = gaussian_filter(np.array(D['z']), 4.5, mode='nearest'); R0 = np.array(J['route'])[:, :2]
def hz(x, y): x, y = np.atleast_1d(x), np.atleast_1d(y); return map_coordinates(Zd, [(np.asarray(y, float)-D['y0'])/D['step'], (np.asarray(x, float)-D['x0'])/D['step']], order=3, mode='nearest')
# 경로: 간격 1 m 로 다시 나눔
def resample(p, d=1.):
    p = np.array(p, float); s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]; k = np.arange(0, s[-1], d); return np.stack([np.interp(k, s, p[:, 0]), np.interp(k, s, p[:, 1])], 1)
_r = resample(R0); _k = int(np.argmin(np.hypot(*(_r-(-85.0, 46.7)).T))); _a = _r[:_k-4]; _t = np.gradient(np.stack([gaussian_filter(_a[:, i], 3, mode='nearest') for i in (0, 1)], 1), axis=0); _t /= np.linalg.norm(_t, axis=1)[:, None]
_a = _a+np.stack([-_t[:, 1], _t[:, 0]], 1)*1.65; _a = _a[_a[:, 0] > -84.6]; SHARED = len(_a)      # 골목 구간은 가운데에서 1.65 m 건물 쪽으로
R = resample(np.r_[_a, [(-85.6, 40.6)], _r[_k:]]); G0 = hz(*R[0])[0]; 
_yy, _xx = np.mgrid[Y0-20:Y1+21:2, X0-20:X1+21:2].astype(float); _z = hz(_xx, _yy)-G0; _w = np.exp(-((_xx-R[0, 0])**2+(_yy-R[0, 1])**2)/2/12**2); _z = _z*(1-_w)      # 출발점 주변은 평평하게
def gz(x, y): x, y = np.atleast_1d(x), np.atleast_1d(y); return map_coordinates(_z, [(np.asarray(y, float)-(Y0-20))/2, (np.asarray(x, float)-(X0-20))/2], order=1, mode='nearest')
# --- 바닥 그림 (잔디·길·횡단보도)
W, H = int((X1-X0)/RES), int((Y1-Y0)/RES); px = lambda p: np.round(np.stack([(np.array(p)[:, 0]-X0)/RES, (Y1-np.array(p)[:, 1])/RES], 1)).astype('i4')
def nz(s, k): return cv2.resize(cv2.GaussianBlur(rng.normal(0, 1, (H//4+1, W//4+1)).astype('f4'), (0, 0), k), (W, H))*s*k*1.8
fine = rng.normal(0, 1, (H, W)).astype('f4'); fine = cv2.GaussianBlur(fine, (0, 0), .9)*1.5; img = np.empty((H, W, 3), 'f4'); img[:] = (52, 104, 84); img += (fine*26+nz(10, 3))[..., None]
def fill(ps, c, s=8):
    m = np.zeros((H, W), 'u1'); cv2.fillPoly(m, [px(p) for p in ps], 1); put(m, c, s)
def put(m, c, s=8): q = m > 0; img[q] = np.array(c, 'f4')+fine[q][:, None]*s
def strokes(L, w): m = np.zeros((H, W), 'u1'); [cv2.polylines(m, [px(p)], False, 1, max(1, int(w/RES)), cv2.LINE_8) for p in L]; return m
g = lambda k, *s: [f for f in F if f['kind'] == k and (not s or f['sub'] in s)]
[fill([f['p']], (40, 82, 62), 30) for f in g('natural', 'wood')]; [fill([f['p']], (92, 128, 164), 14) for f in g('leisure', 'pitch')]; [fill([f['p']], (92, 78, 52), 5) for f in g('natural', 'water')]
[fill([f['p']], (86, 84, 82), 12) for f in g('amenity', 'parking')]; [fill([f['p']], (168, 176, 184), 8) for f in g('place', 'square')+g('highway', 'pedestrian') if f['p'][0] == f['p'][-1]]
PZ = [(-88, 500), (-60, 512), (-46, 511), (-4, 499), (-30, 470), (-48, 470)]; fill([PZ], (176, 178, 180), 9)      # 도서관 앞 광장: 회색·흰색 줄무늬 포장
pzm = np.zeros((H, W), 'u1'); cv2.fillPoly(pzm, [px(PZ)], 1); x = -90.
while x < 0:
    w = float(rng.choice((1.1, 1.8, 2.6))); m = np.zeros((H, W), 'u1'); cv2.fillPoly(m, [px([(x, 465), (x+w, 465), (x+w-4, 515), (x-4, 515)])], 1); put(m & pzm, [(150, 146, 142), (205, 206, 207), (118, 114, 110), (186, 184, 182)][int(rng.integers(4))], 9); x += w
gl = np.zeros((H, W), 'u1'); gl[::15] = 1; gl[:, ::15] = 1; img[(gl & pzm) > 0] *= .88
for f in g('building'): fill([resample(f['p'], .5)], (120, 126, 132), 8); m = strokes([f['p']], 5.); m2 = np.zeros((H, W), 'u1'); put(m, (140, 146, 152), 8)       # 건물 둘레 포장
wid = lambda f: 13.5 if f['lanes'] == '4' else 7.5 if f['sub'] in ('unclassified', 'residential') else 5.
walk = [f for f in g('highway', 'footway', 'path', 'pedestrian') if f['foot'] != 'crossing' and f['p'][0] != f['p'][-1]]; cross = [f for f in F if f['foot'] == 'crossing']
road = np.zeros((H, W), 'u1'); 
for f in g('highway', 'service', 'unclassified', 'residential', 'tertiary'): road |= strokes([f['p']], wid(f))
ws = strokes([f['p'] for f in walk], 3.4); put(cv2.dilate(ws, np.ones((5, 5), 'u1')), (152, 156, 158), 6)
tile = np.zeros((20, 20), 'f4'); tile[0] = tile[:, 0] = -30; tile = np.block([[tile+6, tile-5], [tile-4, tile+3]]); tl = np.tile(tile, (H//40+1, W//40+1))[:H, :W]; q = ws > 0; img[q] = np.array((98, 112, 176), 'f4')+fine[q][:, None]*9+tl[q][:, None]      # 붉은 벽돌
def side(f, o): p = resample(f['p'], 1.); n = np.gradient(p, axis=0); n = np.stack([-n[:, 1], n[:, 0]], 1); return p+n/(np.linalg.norm(n, axis=1)[:, None]+1e-9)*o
for o, w, c in ((1.05, .85, (118, 178, 222)), (-1.45, .35, (72, 84, 118)), (.45, .22, (72, 84, 118))):      # 노란 띠와 갈색 테두리
    m = strokes([side(f, o) for f in walk if len(resample(f['p'], 1.)) > 4], w); q = (m > 0) & (ws > 0); img[q] = np.array(c, 'f4')+fine[q][:, None]*8+tl[q][:, None]*.8
put(cv2.dilate(road, np.ones((7, 7), 'u1')) & ~road, (168, 172, 174), 6); put(road, (78, 75, 73), 11)
for f in g('highway', 'unclassified'):       # 차선
    p = resample(f['p'], 1.); n = np.gradient(p, axis=0); n = np.stack([-n[:, 1], n[:, 0]], 1); n /= np.linalg.norm(n, axis=1)[:, None]+1e-9
    if f['lanes'] == '4': L = [(0., .16, (70, 170, 215), 0)]+[(o, .14, (225, 225, 225), 1) for o in (-3.3, 3.3)]
    else: L = [(0., .14, (70, 170, 215), 0)]
    for o, w, c, dash in L:
        a = px(p+n*o)
        for i in range(0, len(a)-3, 8 if dash else 3): cv2.polylines(img, [a[i:i+4]], False, tuple(map(float, c)), max(1, int(w/RES)), cv2.LINE_AA)
for f in cross:      # 줄무늬 횡단보도: 가운데 선을 따라 폭 4 m
    p = resample(f['p'], .1); s = np.arange(len(p))*.1
    if len(p) < 8: continue
    t = (p[-1]-p[0])/np.linalg.norm(p[-1]-p[0]); n = np.array((-t[1], t[0]))
    for a in np.arange(-1.9, 1.9, .9): cv2.fillPoly(img, [px([p[0]+n*a, p[-1]+n*a, p[-1]+n*(a+.45), p[0]+n*(a+.45)])], (232, 234, 236))
for f in g('highway', 'steps'):       # 계단: 가로 줄무늬
    p = resample(f['p'], .05); t = np.gradient(p, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]+1e-9; n = np.stack([-t[:, 1], t[:, 0]], 1)
    for i in range(0, len(p), 7): cv2.line(img, tuple(map(int, px([p[i]+n[i]*3])[0])), tuple(map(int, px([p[i]-n[i]*3])[0])), (205, 210, 214) if i % 14 else (120, 126, 132), 4)
CAR = []
for f in g('amenity', 'parking'):     # 주차 칸과 차
    a = np.array(f['p'][:-1]); e = np.roll(a, -1, 0)-a; k = int(np.argmax(np.hypot(*e.T))); t = e[k]/np.hypot(*e[k]); n = np.array((-t[1], t[0])); u, v = (a-a[k])@t, (a-a[k])@n; pm = np.zeros((H//8, W//8), 'u1'); cv2.fillPoly(pm, [px(a)//8], 1); inside = lambda q: 0 <= int((Y1-q[1])/RES/8) < H//8 and 0 <= int((q[0]-X0)/RES/8) < W//8 and pm[int((Y1-q[1])/RES/8), int((q[0]-X0)/RES/8)]
    for j, b in enumerate(np.arange(v.min()+2.8, v.max()-2.4, 8.)):
        for c in np.arange(u.min()+1.5, u.max()-1.2, 2.5):
            q = a[k]+t*c+n*b
            if not all(inside(q+t*x+n*y) for x in (-1.2, 1.2) for y in (-2.4, 2.4)): continue
            for x in (-1.25, 1.25): cv2.line(img, tuple(map(int, px([q+t*x-n*2.4])[0])), tuple(map(int, px([q+t*x+n*2.4])[0])), (225, 225, 225), 3)
            if rng.random() < .55: CAR.append((*q, math.atan2(n[1], n[0])))
img = np.clip(img, 0, 255).astype('u1')
# --- 통행 구역: 경로 주변 보도 + 횡단보도 + 건물 앞 이면도로 (계단 제외)
mr = .1; mw, mh = int((X1-X0)/mr), int((Y1-Y0)/mr); mp = lambda p: np.round(np.stack([(np.array(p)[:, 0]-X0)/mr, (Y1-np.array(p)[:, 1])/mr], 1)).astype('i4'); mask = np.zeros((mh, mw), 'u1')
CX = []
for f in g('highway', 'service', 'unclassified'):       # 경로가 찻길을 가로지르는 곳
    q = np.array(f['p'])
    for a, b in zip(q, q[1:]):
        for i in range(10, len(R)-1):
            d1, d2, e = R[i+1]-R[i], b-a, a-R[i]; c = d1[0]*d2[1]-d1[1]*d2[0]
            if abs(c) < 1e-9: continue
            t, u = (e[0]*d2[1]-e[1]*d2[0])/c, (e[0]*d1[1]-e[1]*d1[0])/c
            ext = 3.2/(np.linalg.norm(d2)+1e-9)
            if 0 <= t < 1 and -ext <= u < 1+ext and abs(d1@d2)/np.linalg.norm(d1)/np.linalg.norm(d2) < .5 and not any(abs(i-k['s']) < 8 for k in CX): CX.append(dict(s=i, half=wid(f)/2+2., c=[round(float(v), 2) for v in R[i]], way=f['id']))
CX.sort(key=lambda c: c['s']); print('crossings', [(c['s'], c['half']) for c in CX])
# 차도는 가장자리 0.5 m 까지 막는다. 경로 위의 횡단보도만 연다
rm = np.zeros_like(mask); [cv2.polylines(rm, [mp(f['p'])], False, 255, int(wid(f)/mr)) for f in g('highway', 'service', 'unclassified', 'residential', 'tertiary') if f['id'] != ALLEY]; rb = cv2.dilate(rm, np.ones((11, 11), 'u1'))
for f in walk: cv2.polylines(mask, [mp(f['p'])], False, 255, int(3.4/mr))
cv2.polylines(mask, [mp(R)], False, 255, int(3.2/mr)); mask[rb > 0] = 0; zeb = np.zeros_like(mask)
for c in CX: cv2.polylines(zeb, [mp(R[max(0, int(c['s']-c['half']-1)):int(c['s']+c['half']+2)])], False, 255, int(3.4/mr))
mask |= zeb; keep = np.zeros_like(mask); cv2.polylines(keep, [mp(R)], False, 255, int(60./mr)); mask &= keep
for f in g('building'): cv2.fillPoly(mask, [mp(f['p'])], 0)
for f in g('highway', 'steps'): cv2.polylines(mask, [mp(f['p'])], False, 0, int(4./mr))
t_ = np.zeros_like(mask); cv2.polylines(t_, [mp(R)], False, 255, int(3.2/mr)); t_[rb > 0] = 0; cv2.polylines(t_, [mp(R[:SHARED])], False, 255, int(3./mr)); al = np.zeros_like(mask); cv2.polylines(al, [mp(R[:SHARED]+0)], False, 255, int(3./mr)); mask |= t_ | zeb | (al & ~rb); road_only = np.where((rm > 0) & (cv2.dilate(zeb, np.ones((9, 9), 'u1')) == 0), 255, 0).astype('u1'); cv2.imwrite(f'{P}/maps/cnu/road.png', road_only); n, lab = cv2.connectedComponents(mask); mask[lab != lab[tuple(mp(R[:1])[0][::-1])]] = 0; cv2.imwrite(f'{P}/maps/cnu/walkway_mask.png', mask)
class Obj:
    def __init__(s): s.v, s.t, s.f = [], [], []
    def add(s, v, t, f): b = len(s.v)+1; s.v += list(v); s.t += list(t); s.f += [tuple(b+i for i in q) for q in f]
    def quad(s, p, uv): s.add(p, uv, [(0, 1, 2), (0, 2, 3)])
    def save(s, name, tex=None, kd=(1, 1, 1)):
        V = np.array(s.v, float); f = np.array(s.f)-1; nn = np.cross(V[f[:, 1]]-V[f[:, 0]], V[f[:, 2]]-V[f[:, 0]]); nn /= np.linalg.norm(nn, axis=1)[:, None]+1e-12
        if name.startswith(('ground', 'leaf', 'pine')): u = np.unique(np.round(V, 2), axis=0, return_inverse=True)[1].ravel(); N = np.zeros_like(V); [np.add.at(N, u[f[:, i]], np.nan_to_num(nn)) for i in range(3)]; N = N[u]; N /= np.linalg.norm(N, axis=1)[:, None]+1e-9; idx = f+1
        else: N, idx = nn, np.repeat(np.arange(len(f))[:, None]+1, 3, 1)
        open(f'{M}/{name}.mtl', 'w').write(f'newmtl {name}\nKa 1 1 1\nKd {kd[0]} {kd[1]} {kd[2]}\nKs 0.02 0.02 0.02\nNs 5\n'+(f'map_Kd {tex}\n' if tex else ''))
        with open(f'{M}/{name}.obj', 'w') as o: o.write(f'mtllib {name}.mtl\n'+''.join('v %.3f %.3f %.3f\n' % tuple(p) for p in V)+''.join('vt %.4f %.4f\n' % tuple(p) for p in s.t)+''.join('vn %.3f %.3f %.3f\n' % tuple(p) for p in N)+f'usemtl {name}\n'+''.join('f '+' '.join(f'{a+1}/{a+1}/{b}' for a, b in zip(q, k))+'\n' for q, k in zip(f, idx)))
names = []; save = lambda o, n, *a: (o.save(n, *a), names.append(n)); cg = Obj()
for i, x in enumerate(range(X0, X1, T)):
    for j, y in enumerate(range(Y0, Y1, T)):
        o = Obj(); gx, gy = np.meshgrid(np.arange(0, T+1, 2.), np.arange(0, T+1, 2.)); v = np.stack([x+gx.ravel(), y+gy.ravel(), gz(x+gx.ravel(), y+gy.ravel())], 1); n = gx.shape[1]; q = [(a*n+b, a*n+b+1, a*n+n+b+1, a*n+n+b) for a in range(n-1) for b in range(n-1)]; f = [t for a, b, c, d in q for t in ((a, b, c), (a, c, d))]
        o.add(v, np.stack([gx.ravel()/T, gy.ravel()/T], 1), f); c0, r1 = int((x-X0)/RES), H-int((y-Y0)/RES); t = img[r1-int(T/RES):r1, c0:c0+int(T/RES)]; cv2.imwrite(f'{M}/g{i}_{j}.jpg', cv2.resize(t, (2048, 2048), interpolation=cv2.INTER_CUBIC), [1, 88]); save(o, f'ground{i}_{j}', f'g{i}_{j}.jpg'); cg.add(v, np.zeros((len(v), 2)), f)
cg.save('col_terrain')
# --- 벽 질감
def wall(n, c, win=(150, 120, 92), brick=False):
    f = np.full((512, 512, 3), c, 'f4')
    if brick: 
        for r in range(0, 512, 16): f[r:r+2] *= 1.12; [f.__setitem__((slice(r, r+16), slice(k, k+2)), np.array(c)*1.1) for k in range((r//16 % 2)*20, 512, 40)]
    f[:18] = np.array((205, 208, 210)); 
    for cx in (128, 384): cv2.rectangle(f, (cx-96, 130), (cx+96, 390), (96, 90, 84), -1); f[140:380, cx-86:cx+86] = np.array(win)*np.linspace(.6, 1.1, 240)[:, None, None]; f[140:380, cx-3:cx+3] = (96, 90, 84); f[388:400, cx-100:cx+100] = (205, 208, 210)
    cv2.imwrite(f'{M}/{n}.png', np.clip(f+cv2.GaussianBlur(rng.normal(0, 1, (512, 512)), (0, 0), 1)[..., None]*9, 0, 255))
wall('w0', (92, 112, 156), brick=True); wall('w1', (178, 192, 204)); wall('w2', (196, 200, 202)); wall('w3', (120, 140, 168), brick=True)
def ribbon(n, c):       # 흰 콘크리트 + 가로로 긴 창
    f = np.full((512, 512, 3), c, 'f4'); f[150:350] = np.array((96, 84, 74)); f[158:342] = np.array((140, 118, 96))*np.linspace(.65, 1.1, 184)[:, None, None]
    for x in range(0, 512, 85): f[150:350, x:x+7] = (214, 216, 218)
    f[128:150] *= .93; f[350:364] *= .9; cv2.imwrite(f'{M}/{n}.png', np.clip(f+cv2.GaussianBlur(rng.normal(0, 1, (512, 512)), (0, 0), 2)[..., None]*14, 0, 255))
ribbon('w4', (208, 214, 218)); ribbon('w5', (176, 194, 212))
def stone(h, w): a = np.full((h, w, 3), (172, 190, 214), 'f4')+np.kron(rng.normal(0, 7, (h//32+1, w//48+1)), np.ones((32, 48)))[:h, :w, None]; a[::32] *= .80; a[:, ::48] *= .84; return a
a = stone(1024, 1024); g_ = a[215:]; g_[:] = np.array((112, 100, 90))*np.linspace(1.15, .72, 809)[:, None, None]; g_ += np.kron(rng.normal(0, 5, (26, 17)), np.ones((32, 64)))[:809, :1024, None]; g_[::32] = (66, 62, 60); g_[:, ::64] = (58, 55, 53); g_[:, 1::64] = (58, 55, 53)
for y in range(150, 800, 160): g_[y:y+16] = (74, 70, 68)
for x in range(20, 1000, 128): a[95:155, x:x+96] = (104, 98, 88); a[95:155, x+46:x+50] = (40, 40, 40)
a[205:215] *= .55; cv2.imwrite(f'{M}/lib_front.png', np.clip(a, 0, 255)); a = stone(1024, 1024)
for x in range(20, 1000, 128): a[95:155, x:x+96] = (104, 98, 88); a[95:155, x+46:x+50] = (40, 40, 40)
cv2.imwrite(f'{M}/lib_side.png', np.clip(a, 0, 255))
def tri(p):       # 귀 자르기 삼각형 나누기
    p = [tuple(q) for q in p]; idx = list(range(len(p))); out = []; cr = lambda a, b, c: (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]); guard = 0
    while len(idx) > 3 and guard < 5000:
        for k in range(len(idx)):
            guard += 1; a, b, c = idx[k-1], idx[k], idx[(k+1) % len(idx)]
            if cr(p[a], p[b], p[c]) <= 1e-9: continue
            if any(cr(p[a], p[b], p[q]) >= 0 and cr(p[b], p[c], p[q]) >= 0 and cr(p[c], p[a], p[q]) >= 0 for q in idx if q not in (a, b, c)): continue
            out.append((a, b, c)); idx.pop(k); break
        else: break
    return out+([tuple(idx)] if len(idx) == 3 else [])
WO = {k: Obj() for k in range(6)}; LF, LS, unit = Obj(), Obj(), Obj(); STY = {'공과대학 3호관': 5, '공과대학1호관': 4, '공과대학 5호관': 4, '산학연교육연구관': 2, '융합교육혁신센터': 2, '충남대학교 정보화본부': 1, '충남대학교 본부': 5, '공과대학 2호관': 5, '공과대학 4호관': 1, '제2학생회관': 3}; WHITE = ('공과대학 3호관', '융합교육혁신센터', '충남대학교 도서관 별관', '충남대학교 본부', '공과대학 2호관'); roof = Obj(); roof2 = Obj(); BL = []; HT = {'충남대학교 중앙도서관 (N1)': 21., '공과대학1호관': 17., '제1학생회관': 14., '충남대학교 본부': 21., '백마상': 3.5}
def boxu(o, x, y, z, l, w, h):
    q = [(x-l/2, y-w/2), (x+l/2, y-w/2), (x+l/2, y+w/2), (x-l/2, y+w/2)]; [o.quad([(*q[i], z), (*q[(i+1) % 4], z), (*q[(i+1) % 4], z+h), (*q[i], z+h)], [(0, 0)]*4) for i in range(4)]; o.quad([(*e, z+h) for e in q], [(0, 0)]*4)
for f in g('building'):
    p = np.array(f['p'][:-1] if f['p'][0] == f['p'][-1] else f['p']); a = .5*np.sum(p[:, 0]*np.roll(p[:, 1], -1)-np.roll(p[:, 0], -1)*p[:, 1])
    if a < 0: p = p[::-1]
    if abs(a) < 12: continue
    lv = str(f['lv'] or ''); lv = float(lv.split(';')[0]) if lv.split(';')[0].replace('.', '').isdigit() else 3 if abs(a) > 400 else 1; h = HT.get(f['name'], lv*3.6+1); z = gz(p[:, 0], p[:, 1]); base, top = float(z.min())-1., float(z.max())+h; k = STY.get(f['name'], f['id'] % 6); lib = f['name'] == '충남대학교 중앙도서관 (N1)'
    for q, r in zip(p, np.roll(p, -1, 0)):
        L = np.hypot(*(r-q)); u = max(1, round(L/6)); n = max(1, round((top-base)/3.6))
        if lib: nr = (r-q)/(L+1e-9); fr = -nr[0] < -.5 and L > 6; u = max(1, round(L/18)); (LF if fr else LS).quad([(*q, base+1), (*r, base+1), (*r, top), (*q, top)], [(0, 0), (u, 0), (u, 1), (0, 1)])
        else: WO[k].quad([(*q, base), (*r, base), (*r, top), (*q, top)], [(0, 0), (u, 0), (u, n), (0, n)])
    if abs(a) > 250:      # 옥상 설비
        cc = p.mean(0); poly = p.astype('f4').reshape(-1, 1, 2)
        for _ in range(int(min(14, abs(a)/140))):
            e = cc+rng.normal(0, 1, 2)*np.ptp(p, 0)*.22
            if cv2.pointPolygonTest(poly, (float(e[0]), float(e[1])), True) > 2.5: boxu(unit, *e, top, rng.uniform(1.5, 4), rng.uniform(1.2, 2.5), rng.uniform(.9, 2.4))
    t = tri(p); (roof2 if f['name'] in WHITE else roof).add([(*q, top) for q in p], [(0, 0)]*len(p), t); BL.append((f, p, base, top))
for k, o in WO.items():
    if o.v: save(o, f'walls{k}', f'w{k}.png')
save(LF, 'libfront', 'lib_front.png'); save(LS, 'libside', 'lib_side.png'); save(unit, 'units', None, (.70, .72, .74))
cnu = Obj()      # 광장의 CNU 글자 조형물
for ch, x in zip('CNU', (-47., -44., -41.)):
    z = gz(x, 497.)[0]; b = dict(C=[(-.9, 0, 0, .5, 2.4), (0, 0, 0, 2.2, .45), (0, 0, 1.95, 2.2, .45)], N=[(-.85, 0, 0, .45, 2.4), (.85, 0, 0, .45, 2.4), (-.4, 0, 1.3, .5, .8), (0, 0, .8, .5, .8), (.4, 0, .3, .5, .8)], U=[(-.85, 0, 0, .45, 2.4), (.85, 0, 0, .45, 2.4), (0, 0, 0, 2.1, .45)])[ch]; [boxu(cnu, x+a_, 497.+b_, z+c_, l_, .5, h_) for a_, b_, c_, l_, h_ in b]
lob = Obj(); lz = gz(-40., 505.)[0]; boxu(lob, -40., 511.5, lz+4.0, 24., 6., .7); save(lob, 'canopy', None, (.88, .90, .91))
save(cnu, 'cnu', None, (.82, .84, .86))
save(roof, 'roof', None, (.33, .60, .45)); save(roof2, 'roof2', None, (.72, .74, .75))
# --- 나무: 보도 양옆 가로수와 숲
rd = cv2.resize(road, (W//4, H//4), interpolation=cv2.INTER_NEAREST); bm = np.zeros((mh, mw), 'u1'); [cv2.fillPoly(bm, [mp(f['p'])], 1) for f in g('building')]; bm = cv2.dilate(bm, np.ones((41, 41), 'u1')); md = cv2.dilate(mask, np.ones((9, 9), 'u1'))
def free(x, y, forest=False):
    i, j = int((Y1-y)/mr), int((x-X0)/mr)
    if not (0 <= i < mh and 0 <= j < mw) or bm[i, j] or md[i, j]: return False
    return not rd[min(H//4-1, int((Y1-y)/RES/4)), min(W//4-1, int((x-X0)/RES/4))]
TR = []
for f in walk:
    p = resample(f['p'], 1.)
    if len(p) < 12: continue
    n = np.gradient(p, axis=0); n = np.stack([-n[:, 1], n[:, 0]], 1); n /= np.linalg.norm(n, axis=1)[:, None]
    for i in range(4, len(p)-3, 8):
        for sd in (-1, 1):
            for o in (2.7, 3.3, 3.9):
                q = p[i]+n[i]*sd*o
                if free(*q):
                    if all(math.dist(q, t[:2]) > 5 for t in TR): TR.append((*q, rng.uniform(.85, 1.25), 0))
                    break
wm = np.zeros((mh, mw), 'u1'); [cv2.fillPoly(wm, [mp(f['p'])], 1) for f in g('natural', 'wood')]
block = np.zeros((mh, mw), 'u1'); [cv2.fillPoly(block, [mp(f['p'])], 1) for f in g('leisure', 'pitch')+g('natural', 'water')+g('amenity', 'parking')+[dict(p=PZ)]]; block = cv2.dilate(block, np.ones((31, 31), 'u1')); nr_ = np.zeros((mh, mw), 'u1'); cv2.polylines(nr_, [mp(R)], False, 1, int(190/mr))
for _ in range(1500):      # 건물 사이 잔디의 나무
    x, y = rng.uniform(X0+3, X1-3), rng.uniform(Y0+3, Y1-3); i, j = int((Y1-y)/mr), int((x-X0)/mr)
    if nr_[i, j] and not block[i, j] and not wm[i, j] and free(x, y) and free(x+1.6, y) and free(x-1.6, y) and free(x, y+1.6) and free(x, y-1.6) and all(abs(x-t[0]) > 5.5 or abs(y-t[1]) > 5.5 for t in TR): TR.append((x, y, rng.uniform(.8, 1.35), 0))
for _ in range(9000):
    x, y = rng.uniform(X0+3, X1-3), rng.uniform(Y0+3, Y1-3); i, j = int((Y1-y)/mr), int((x-X0)/mr)
    if wm[i, j] and free(x, y) and all(abs(x-t[0]) > 4.2 or abs(y-t[1]) > 4.2 for t in TR): TR.append((x, y, rng.uniform(1.2, 1.9), 1))
def foliage(n, c, d):     # 잎 질감: 밝고 어두운 얼룩을 겹친다
    a = np.zeros((256, 256, 3), 'f4')+np.array(c); 
    for sz, am in ((1.2, 34), (3, 30), (9, 16)): e = rng.normal(0, 1, (256, 256)).astype('f4'); e = cv2.GaussianBlur(np.tile(e, (3, 3)), (0, 0), sz)[256:512, 256:512]; a += (e/e.std()*am*d)[..., None]*np.array((.6, 1., .8))
    cv2.imwrite(f'{M}/{n}.png', np.clip(a, 0, 255))
foliage('fa', (38, 92, 58), 1.); foliage('fb', (40, 108, 78), 1.); foliage('fc', (44, 74, 44), .9); foliage('fr', (38, 44, 142), .9); foliage('fh', (34, 82, 50), .9)
def boxh(o, x, y, z, a, l, w, h):
    c, k = math.cos(a), math.sin(a); q = [(x+c*u*l/2-k*v*w/2, y+k*u*l/2+c*v*w/2) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    for i in range(4): j = (i+1) % 4; L = math.dist(q[i], q[j]); o.quad([(*q[i], z), (*q[j], z), (*q[j], z+h), (*q[i], z+h)], [(0, 0), (L, 0), (L, h), (0, h)])
    o.quad([(*p, z+h) for p in q], [(0, 0), (l, 0), (l, w), (0, w)])
trunk = Obj(); leaf = [Obj() for _ in range(3)]; pine = Obj(); red = Obj(); hedge = Obj()
def ball(o, c, r, n=7):
    P_ = [[(c[0]+r*k*math.cos(a)*math.sin(b), c[1]+r*k*math.sin(a)*math.sin(b), c[2]+.9*r*k*math.cos(b)) for a in np.linspace(0, 2*math.pi, n+1)] for b, k in zip(np.linspace(0, math.pi, 5), 1+.12*rng.normal(size=5))]
    for i in range(4):
        for k in range(n): o.quad([P_[i][k], P_[i+1][k], P_[i+1][k+1], P_[i][k+1]], [(k/2, i/2), (k/2, (i+1)/2), ((k+1)/2, (i+1)/2), ((k+1)/2, i/2)])
for x, y, s, w in TR:
    z = gz(x, y)[0]-.2; r = .13*s; [trunk.quad([(x+r*math.cos(a), y+r*math.sin(a), z), (x+r*math.cos(b), y+r*math.sin(b), z), (x+r*math.cos(b), y+r*math.sin(b), z+3.2*s), (x+r*math.cos(a), y+r*math.sin(a), z+3.2*s)], [(0, 0)]*4) for a, b in zip(np.arange(5)*1.2566, np.arange(1, 6)*1.2566)]; k = int(rng.integers(3))
    if (w and rng.random() < .45) or (not w and rng.random() < .35):       # 소나무: 납작한 잎 뭉치를 층층이
        [ball(pine, (x+a*s, y+b*s, z+c*s), e*s, 6) for a, b, c, e in ((.5, .2, 2.9, 1.15), (-.5, -.3, 3.5, 1.05), (.1, .1, 4.2, .85))]
    elif w: ball(leaf[k], (x, y, z+4.2*s), 2.3*s, 7)
    elif rng.random() < .12: [ball(red, (x+a, y+b, z+c), e) for a, b, c, e in ((0, 0, 2.9, 1.2), (.6, .3, 2.5, .8), (-.5, -.3, 2.6, .8))]
    else: [ball(leaf[k], (x+a*s, y+b*s, z+c*s), e*s) for a, b, c, e in ((0, 0, 4.1, 1.35), (.7, .4, 3.4, .95), (-.6, .3, 3.5, .95), (0, -.7, 3.4, .95))]
for f in walk:       # 보도와 차도 사이 낮은 울타리 나무
    p = resample(f['p'], 1.)
    if len(p) < 20: continue
    n = np.gradient(p, axis=0); n = np.stack([-n[:, 1], n[:, 0]], 1); n /= np.linalg.norm(n, axis=1)[:, None]
    for i in range(8, len(p)-6, 8):
        for sd in (-1, 1):
            if all(free(*(p[i+k]+n[i+k]*sd*2.75)) for k in (-3, 0, 3)) or all(free(*(p[i+k]+n[i+k]*sd*3.5)) for k in (-3, 0, 3)): c = p[i]+n[i]*sd*(2.75 if all(free(*(p[i+k]+n[i+k]*sd*2.75)) for k in (-3, 0, 3)) else 3.5); boxh(hedge, *c, gz(*c)[0]-.1, math.atan2(-n[i][0], n[i][1]), 5.2, .75, .68)
save(trunk, 'trunk', None, (.36, .27, .19)); [save(o, f'leaf{k}', c) for k, (o, c) in enumerate(zip(leaf, ('fa.png', 'fb.png', 'fa.png')))]; save(pine, 'pine', 'fc.png'); save(red, 'leafred', 'fr.png'); save(hedge, 'hedge', 'fh.png')
# --- 주차된 차와 가로등
CAR = [c for c in CAR if free(c[0], c[1]) or True]; CAR = [c for c in CAR if not md[int((Y1-c[1])/mr), int((c[0]-X0)/mr)] and not bm[int((Y1-c[1])/mr), int((c[0]-X0)/mr)]]
body = [Obj() for _ in range(4)]; dark = Obj(); lampo = Obj(); head = Obj()
def boxm(o, x, y, z, a, l, w, h, taper=1.):
    c, k = math.cos(a), math.sin(a); q = [(x+c*u*l/2-k*v*w/2, y+k*u*l/2+c*v*w/2, z) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]; t = [(x+c*u*l/2*taper-k*v*w/2*.88, y+k*u*l/2*taper+c*v*w/2*.88, z+h) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))] if taper < 1 else [(a_, b_, z+h) for a_, b_, _ in q]
    for i in range(4): j = (i+1) % 4; o.quad([q[i], q[j], t[j], t[i]], [(0, 0)]*4)
    o.quad(t, [(0, 0)]*4)
for i, (x, y, a) in enumerate(CAR): z = gz(x, y)[0]; b = body[int(rng.integers(4))]; boxm(b, x, y, z+.28, a, 4.4, 1.8, .62); boxm(dark, x-.2*math.cos(a), y-.2*math.sin(a), z+.90, a, 2.7, 1.62, .55, .68); [boxm(dark, x+s*1.35*math.cos(a), y+s*1.35*math.sin(a), z, a, .62, 1.84, .6) for s in (-1, 1)]
LP = []
for f in g('highway', 'unclassified'):
    p = resample(f['p'], 1.); n = np.gradient(p, axis=0); n = np.stack([-n[:, 1], n[:, 0]], 1); n /= np.linalg.norm(n, axis=1)[:, None]; hw = wid(f)/2+.55
    for i in range(6, len(p)-4, 28):
        for sd in (-1, 1):
            x, y = p[i]+n[i]*sd*hw
            if free(x, y): z = gz(x, y)[0]; boxm(lampo, x, y, z-.2, 0, .14, .14, 6.2); ex, ey = x-n[i][0]*sd*1.1, y-n[i][1]*sd*1.1; boxm(lampo, (x+ex)/2, (y+ey)/2, z+5.9, math.atan2(n[i][1], n[i][0]), 1.2, .08, .08); boxm(head, ex, ey, z+5.82, math.atan2(n[i][1], n[i][0]), .55, .22, .1); LP.append((x, y))
[save(o, f'car{k}', None, c) for k, (o, c) in enumerate(zip(body, ((.85, .86, .88), (.12, .13, .15), (.45, .47, .50), (.20, .28, .45))))]; save(dark, 'cardark', None, (.06, .07, .08)); save(lampo, 'lamp', None, (.28, .30, .33)); save(head, 'lamphead', None, (.95, .93, .82)); print(len(CAR), 'cars', len(LP), 'lamps')
# --- 건물 이름판
fn = next((f for f in ('/mnt/c/Windows/Fonts/malgunbd.ttf', '/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf') if os.path.exists(f)), None)
if fn:
    for f, p, base, top in BL:
        lab = {'공과대학 3호관': '공과대학 3호관', '충남대학교 중앙도서관 (N1)': '중앙도서관', '충남대학교 정보화본부': '정보화본부', '충남대학교 본부': '대학본부', '공과대학1호관': '공과대학 1호관', '제2학생회관': '제2학생회관'}.get(f['name'])
        if not lab: continue
        best = None                       # 경로에서 가장 잘 보이는 벽
        for q, r in zip(p, np.roll(p, -1, 0)):
            L = np.hypot(*(r-q)); c = (q+r)/2; nn = np.array((r[1]-q[1], q[0]-r[0]))/(L+1e-9); d = R-c; vis = (d@nn)/(np.hypot(*d.T)+1); sc = min(L, 14)*vis.max()/(1+np.hypot(*d.T).min()/40)
            if L > 7 and (best is None or sc > best[0]): best = (sc, q, r, nn, L)
        if not best: continue
        _, q, r, nn, L = best; w = min(L*.8, len(lab)*1.7); h = w/len(lab)*1.25; im = Image.new('RGB', (int(1024), int(1024*h/w)), (27, 54, 93)); ImageDraw.Draw(im).text((512, im.height/2), lab, font=ImageFont.truetype(fn, int(im.height*.68)), fill=(255, 255, 255), anchor='mm'); n = f"sign{f['id']}"; im.save(f'{M}/{n}.png'); c = (q+r)/2+nn*.12; t = (r-q)/L*w/2; zt = min(top-.4, gz(*c)[0]+8.5); o = Obj(); o.quad([(*(c-t), zt-h), (*(c+t), zt-h), (*(c+t), zt), (*(c-t), zt)], [(0, 0), (1, 0), (1, 1), (0, 1)]); save(o, n, n+'.png')
uri = lambda n: f'<mesh><uri>package://ranger_delivery_nav/meshes/cnu/{n}.obj</uri></mesh>'; vis = ''.join(f'<visual name="{n}"><geometry>{uri(n)}</geometry></visual>' for n in names)
col = f'<collision name="terrain"><geometry>{uri("col_terrain")}</geometry><surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>'
b = open(f'{P}/worlds/campus.sdf').read(); head = b[:b.index('<model name="campus">')].replace('<world name="campus">', '<world name="cnu">').replace('36.3665', str(J['origin'][0])).replace('127.3445', str(J['origin'][1]))
open(f'{P}/worlds/cnu.sdf', 'w').write(head+f'<model name="cnu"><static>true</static><link name="l">{vis}{col}</link></model>\n<!--SCENARIO-->\n</world></sdf>\n')
s = np.r_[0, np.cumsum(np.hypot(*np.diff(R, axis=0).T))]; z = gz(*R.T); sl = np.gradient(z, s)*100; wmain = next(f for f in F if f['id'] == 25381957); ybr = next(f for f in F if f['id'] == 1311706751); RD = [[wid(f), f['p']] for f in g('highway', 'service', 'unclassified', 'residential')]
json.dump(dict(shared=[0, SHARED-2], alley=next(f['p'] for f in F if f['id'] == ALLEY), roads=RD, crossings=CX, main=wmain['p'][::-1], ybranch=ybr['p'], side={str(c['way']): next(f['p'] for f in F if f['id'] == c['way']) for c in CX}, route=[[round(float(a), 2), round(float(b), 2), round(float(c), 2)] for (a, b), c in zip(R, z)], x0=X0, y0=Y0, x1=X1, y1=Y1, res=mr, buildings=[[f['name'] or '', np.round(p, 2).tolist(), round(base, 2), round(top, 2)] for f, p, base, top in BL]), open(f'{P}/maps/cnu/route.json', 'w'), ensure_ascii=False)
np.savez_compressed(f'{P}/maps/cnu/height.npz', z=_z.astype('f4'), x0=X0-20, y0=Y0-20, step=2.)
cv2.imwrite(f'{P}/maps/cnu/preview.jpg', cv2.resize(img, (W//10, H//10), interpolation=cv2.INTER_AREA)); print('route %.0f m, rise %.1f..%.1f m, slope max %.1f %% min %.1f %%' % (s[-1], z.min(), z.max(), sl.max(), sl.min()), len(BL), 'buildings', len(TR), 'trees', len(names), 'meshes')
