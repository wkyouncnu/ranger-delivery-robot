#!/usr/bin/env python3
"""시나리오 월드 생성: make_scenario.py <이름> <seed> <출력 폴더>
scene.sdf 와 scene.json(보행자 시간별 위치, 장애물)을 만든다. 보행자는 로봇을 피해 주지 않는다."""
import json, math, os, sys, random
NAMES = dict(clear='장애물 없음', static='서 있는 사람·적치물', oncoming='마주 오는 보행자·추월', crossing='옆에서 가로지르는 보행자', sandwich='한계 시험: 느린 사람과 마주 오는 사람이 동시에 양쪽을 막음', blocked='보도 폐쇄 우회', wait='사람이 길을 막았다 비킴', mixed='혼합 (정지·대향·횡단)', signal='신호 횡단보도와 지나가는 차량', cnu='충남대: 공과대학 3호관 → 중앙도서관')
T0 = 25.0      # 로봇 출발 시각 [s, 시뮬레이션 시계]
V = 0.95       # 만남 시각 계산에 쓰는 로봇 예상 속도
def at(s):     # 경로 거리 -> 위치 (직선 두 구간)
    return (s, 0.) if s <= 46 else (46., s-46.)
ZG = None
def ground(x, y):      # 지형 높이 (평지 월드는 0)
    if ZG is None: return 0.
    u, v = (x-ZG['x0'])/ZG['step'], (y-ZG['y0'])/ZG['step']; i, j = int(v), int(u); a, b = v-i, u-j; z = ZG['z']; return float(z[i, j]*(1-a)*(1-b)+z[i, j+1]*(1-a)*b+z[i+1, j]*a*(1-b)+z[i+1, j+1]*a*b)
def load_ground(f):
    global ZG
    import numpy as np
    if os.path.exists(f): f = np.load(f); ZG = dict(z=f['z'], x0=float(f['x0']), y0=float(f['y0']), step=float(f['step']))
def car_pose(w, t):      # w: [(시각, x, y)...] -> (x, y, 방향)
    if t <= w[0][0]: a, b, k = w[0], w[1], 0.
    elif t >= w[-1][0]: a, b, k = w[-2], w[-1], 1.
    else:
        lo, hi = 0, len(w)-1
        while hi-lo > 1: m = (lo+hi)//2; lo, hi = (m, hi) if w[m][0] <= t else (lo, m)
        a, b = w[lo], w[hi]; k = (t-a[0])/(b[0]-a[0])
    return a[1]+k*(b[1]-a[1]), a[2]+k*(b[2]-a[2]), math.atan2(b[2]-a[2], b[1]-a[1])
def car_paths(j, r, arr):
    """움직이는 차: 큰길을 지나가는 차, 옆길로 꺾어 들어가며 보도를 가로지르는 차, 갈림길을 지나는 차"""
    import numpy as np
    def rs(p, d=1.): p = np.array(p, float); s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]; k = np.arange(0, s[-1], d); return np.stack([np.interp(k, s, p[:, 0]), np.interp(k, s, p[:, 1])], 1)
    def off(p, o): t = np.gradient(p, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]+1e-9; return p+np.stack([t[:, 1], -t[:, 0]], 1)*o      # 오른쪽 차로
    def smooth(p, n=9): q = np.pad(p, ((n//2, n//2), (0, 0)), 'edge'); return np.stack([np.convolve(q[:, k], np.ones(n)/n, 'valid') for k in (0, 1)], 1)
    main = rs(j['main']); out = []
    def add(p, v, i, t): p = rs(p); k = int(np.argmin(np.hypot(*(p-np.array(i)).T))); out.append([(round(t+(n-k)/v, 3), round(float(a), 3), round(float(b), 3)) for n, (a, b) in enumerate(p)])
    for c in j['crossings']:
        cc = np.array(c['c']); v = r.uniform(3.6, 4.4); t = arr(c['s'])+r.uniform(-2, 5)
        if str(c['way']) == '1311706751': y = rs(j['ybranch']); up = smooth(np.r_[off(main, 1.7)[-110:-7], off(y, 1.8)[7:]]); dn = off(y[::-1], 1.8); add(up, v, cc, t); add(dn, v, cc, t+r.uniform(6, 9)); continue
        if c['s'] < 100 or r.random() > .8: continue      # 출발 골목은 로봇과 차가 같은 길을 쓰므로 차를 넣지 않는다
        sd = rs(j['side'][str(c['way'])]); sd = sd if np.hypot(*(sd[0]-cc)) < np.hypot(*(sd[-1]-cc)) else sd[::-1]; k = int(np.argmin(np.hypot(*(main-sd[0]).T))); i0 = max(0, k-90); ln = off(main, 4.8)
        if r.random() < .7: add(smooth(np.r_[ln[i0:k-5], sd[4:45]]), v, cc, t)                       # 큰길 -> 옆길 (우회전)
        else: add(smooth(np.r_[sd[4:45][::-1], ln[k+6:k+120]]), v, cc, t)                          # 옆길 -> 큰길
    al = rs(j['alley']); al = al if al[0][0] > al[-1][0] else al[::-1]; k = int(np.argmin(np.hypot(*(main-al[-1]).T))); side_ = rs(j['side'].get('468619465', [[-34.5, 39.1], [-25., 106.1]])); side_ = side_ if side_[0][1] < side_[-1][1] else side_[::-1]; jn = int(np.argmin(np.hypot(*(al-side_[0]).T)))
    w_in = smooth(np.r_[off(main, 4.8)[max(0, k-80):k-5], off(al[::-1], -.7)[4:len(al)-jn-3], side_[4:60]]); add(w_in, r.uniform(2.6, 3.2), al[min(len(al)-1, jn+22)], arr(26)+r.uniform(0, 8))          # 큰길에서 골목으로 들어와 로봇과 마주 온다
    w_out = smooth(np.r_[side_[4:60][::-1], off(al, .9)[jn+3:len(al)-4], off(main, 4.8)[k+6:k+110]]); add(w_out, r.uniform(2.6, 3.2), al[min(len(al)-1, jn+30)], arr(62)+r.uniform(0, 8))      # 뒤에서 와서 로봇을 지나 큰길로 나간다
    for n in range(7):                                                                             # 그냥 지나가는 차
        p = off(main, r.choice((1.7, 4.9))) if n % 2 else off(main[::-1], r.choice((1.7, 4.9))); s = 70+n*62; add(p, r.uniform(5., 6.5), main[min(len(main)-1, 210+s)], arr(s)+r.uniform(-8, 8))
    return out
def build_cnu(seed, d):
    """실제 경로 702 m 위에 정지·대향·횡단을 고르게 놓는다. 만나는 시각은 로봇 속도 0.93 m/s 로 어림"""
    import numpy as np
    j = json.load(open(f'{d}/route.json', encoding='utf-8')); R = np.array(j['route'])[:, :2]; load_ground(f'{d}/height.npz'); r = random.Random(f'cnu{seed}'); box, ppl = [], []; n = len(R)
    T = np.gradient(R, axis=0); T = np.stack([np.convolve(np.pad(T[:, k], 4, 'edge'), np.ones(9)/9, 'valid') for k in (0, 1)], 1); T /= np.linalg.norm(T, axis=1)[:, None]; N = np.stack([-T[:, 1], T[:, 0]], 1); P = lambda s, l: tuple(float(q) for q in R[max(0, min(n-1, int(s)))]+N[max(0, min(n-1, int(s)))]*l)
    side = 1; A, B = map(int, os.environ.get('CNU_RANGE', f'0,{n-1}').split(',')); arr = lambda s: T0+(s-A)/.93+(min(s, j['shared'][1])*.75 if A < 5 else 0)+2.5*sum(A < c['s'] < s for c in j['crossings'])      # CNU_RANGE=370,420 처럼 한 구간만 시험할 수 있다
    for i, s in enumerate((62, 125, 195, 262, 318, 376, 428, 478, 552, 640)):
        side = -side; l = side*r.uniform(.8, 1.1)
        if i % 3 == 0: ppl.append([(0, *P(s, l)), (900., P(s, l)[0]+.001, P(s, l)[1])]); ppl.append([(0, *P(s+1, l)), (900., P(s+1, l)[0]-.001, P(s+1, l)[1])])
        else: x, y = P(s, l); box.append((x, y, .5, .45, .55+.3*(i % 2), ('0.62 0.44 0.26', '0.95 0.38 0.08')[i % 2]))
    for s in (46, 108, 180, 215, 290, 335, 412, 462, 540, 600, 665):        # 마주 오는 사람: 60 m 앞에서 걸어와 30 m 뒤로 지나간다
        v = r.uniform(.9, 1.3); l = r.choice((-1, 1))*r.uniform(.6, 1.1); t = arr(s); ppl.append([(t+(s-q)/v, *P(q, l)) for q in range(min(n-1, s+60), max(0, s-30), -6)])
    for s in (75, 142, 205, 250, 305, 440, 490, 575, 620):             # 가로지르는 사람
        v = r.uniform(.85, 1.2); q = r.choice((-1, 1)); t = arr(s)+r.uniform(-1, 2); ppl.append([(t+l/v, *P(s, q*l)) for l in (-6., -3., 0., 3., 6.)])
    if A: ppl = [w for w in ppl if len(w) == 2 or w[-1][0] > 0]
    for w in ppl:
        if w[0][0] < 1: w[0] = (0., *w[0][1:])
    return dict(name='cnu', title=NAMES['cnu'], seed=seed, t0=T0, people=ppl, boxes=box, cars=[], vehicles=car_paths(j, r, arr), signal=None, goal=[*P(B, 0), math.atan2(T[B][1], T[B][0])], route=[[*P(s, 0), math.atan2(T[s][1], T[s][0])] for s in range(A, B+1)], start=[*P(A, 0), math.atan2(T[A+2][1], T[A+2][0])])
def build(name, seed):
    r = random.Random(f'{name}{seed}'); box, ppl, car, sig = [], [], [], None; u = r.uniform
    def walk(pts, t0, v, kind='walk'):      # pts: 지나는 점, t0 출발 시각
        t, w = t0, [(t0, *pts[0])]
        for a, b in zip(pts, pts[1:]): t += math.dist(a, b)/v; w.append((t, *b))
        ppl.append(w)
    def stand(x, y, yaw): ppl.append([(0, x, y), (900., x+1e-3*math.cos(yaw), y+1e-3*math.sin(yaw))])
    def static(ss):
        side = r.choice((-1, 1))
        for i, s in enumerate(ss):
            x, y = at(s); lat = side*u(.75, 1.15); side = -side; p = (x, lat) if s <= 46 else (46-lat, y); k = i % 4
            if k == 0: stand(*p, u(-3, 3)); stand(p[0]+(.75 if s <= 46 else 0), p[1]+(0 if s <= 46 else .75), u(-3, 3))
            elif k == 1: box.append((*p, .55, .45, .50, '0.62 0.44 0.26')); box.append((p[0]+.1, p[1], .40, .35, .85, '0.70 0.52 0.32'))
            elif k == 2: box.append((*p, .34, .34, .70, '0.95 0.38 0.08'))
            else: box.append((*p, .30, 1.15, .95, '0.16 0.55 0.42') if s > 46 else (*p, 1.15, .30, .95, '0.16 0.55 0.42'))
    def oncoming(ss):
        for s in ss:                         # 로봇이 s 지점을 지날 때 만난다
            v = u(.9, 1.3); t = T0+s/V; lat = r.choice((-1, 1))*u(.55, 1.15); d = 22.
            if s <= 46: a, b = (s+v*min(d, 45-s if s > 30 else d), lat), (-1., lat); a = (min(a[0], 45.), lat); walk([a, b], t-math.dist(a, (s, lat))/v, v)
            else: y = s-46; a, b = (46+lat, 30.), (46+lat, 2.5); walk([a, b, (50., 2.5+0*lat)], t-(30-y)/v, v)
    def crossing(ss):
        for s in ss:
            v = u(.8, 1.25); t = T0+1+s/V+u(-1., 1.); q = r.choice((-1, 1)); x, y = at(s); d = 7.
            a, b = ((x, -q*d), (x, q*d)) if s <= 46 else ((x-q*3.4, y), (x+q*3.4, y)); walk([a, b], t-math.dist(a, (x, y))/v, v)
    if name == 'static': static([9, 14.5, 21, 37, 53, 59, 66])
    if name == 'oncoming': oncoming([20, 30, 40, 56, 66]); walk([(5+u(0, 1), .85), (12, .85), (12, 6)], T0, .45)
    if name == 'sandwich': oncoming([12, 20, 38, 56, 64]); walk([(9+u(0, 2), .7), (45, .7)], T0, .45)
    if name == 'crossing': crossing([13, 21, 29, 40, 55, 63, 69])
    if name == 'blocked':
        for y in (-1.2, -.4, .4, 1.2): box.append((21+u(-.3, .3), y, .30, .72, 1.0, '0.95 0.45 0.05'))
    if name == 'wait':
        for i, d in enumerate((-1.15, -.4, .35, 1.1)):
            x, y = 46+d, 9+u(-.2, .2); t = T0+46/V+u(24, 30)+i*.6; w = [(0, x, y), (t, x+.001, y)]; q = -1 if d < 0 else 1; w.append((t+2, x+q*1.2, y+1)); w.append((t+6, 46+q*5, y+2.5+i*.4)); ppl.append(w)
    if name == 'mixed': static([10, 36, 58]); oncoming([17, 41, 65]); crossing([24, 29, 52, 70])
    if name == 'signal':     # 로봇이 도착할 무렵 빨간불이고 차가 지나간다
        arr = T0+25/V; off = arr+u(6, 14); sig = dict(period=60., green=26., offset=off-60., pos=[(25.6, 2.0), (32.4, 2.0)], lamps=2)
        for x, d, t in ((27.5, -1, off-u(9, 11)), (30.5, 1, off-u(5, 7)), (27.5, -1, off+26+u(4, 6)), (30.5, 1, off+26+u(8, 10))): car.append((x, d, 5.5, t))     # x, 방향, 속도, y=0 통과 시각
        oncoming([38])
    return dict(name=name, title=NAMES[name], seed=seed, t0=T0, people=ppl, boxes=box, cars=car, signal=sig)
def car_y(c, t): return c[1]*c[2]*(t-c[3])
def pos(w, t):
    """보행자 위치. 평가와 시각화가 같은 식을 쓴다"""
    if t <= w[0][0]: return w[0][1:]
    for a, b in zip(w, w[1:]):
        if t <= b[0]: k = (t-a[0])/(b[0]-a[0]); return (a[1]+k*(b[1]-a[1]), a[2]+k*(b[2]-a[2]))
    return w[-1][1:]
def sdf(sc, base, act):
    o = []
    for i, (x, y, a, b, h, c) in enumerate(sc['boxes']):
        g = f'<geometry><box><size>{a} {b} {h}</size></box></geometry>'; o.append(f'<model name="obs{i}"><static>true</static><pose>{x} {y} {h/2+ground(x, y)} 0 0 0</pose><link name="l"><visual name="v">{g}<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual><collision name="c">{g}</collision></link></model>')
    def body(col, solid=True):
        q = lambda a, b, h, px, z, k, n, c=True: f'<visual name="v{n}"><pose>{px} 0 {z} 0 0 0</pose><geometry><box><size>{a} {b} {h}</size></box></geometry><material><ambient>{k} 1</ambient><diffuse>{k} 1</diffuse></material></visual>'+(f'<collision name="c{n}"><pose>{px} 0 {z} 0 0 0</pose><geometry><box><size>{a} {b} {h}</size></box></geometry></collision>' if c and solid else '')
        return q(4.3, 1.75, .55, 0, .58, col, 0)+q(2.3, 1.55, .52, -.15, 1.11, '0.10 0.13 0.16', 1)+q(1.7, 1.5, .06, -.2, 1.39, col, 6, False)+''.join(q(.62, .22, .62, x, .31, '0.04 0.04 0.04', f'{n}{y > 0:d}', False).replace(f'<pose>{x} 0 ', f'<pose>{x} {y} ') for n, x in ((2, 1.35), (3, -1.35)) for y in (-.8, .8))+q(.06, 1.4, .12, 2.15, .66, '0.95 0.95 0.85', 4, False)+q(.06, 1.4, .12, -2.15, .70, '0.75 0.05 0.05', 5, False)
    COL = ('0.80 0.82 0.85', '0.62 0.10 0.10', '0.15 0.25 0.45', '0.85 0.70 0.15', '0.12 0.13 0.15', '0.90 0.91 0.92')
    for i, c in enumerate(sc['cars']):
        x, d, v, _ = c; o.append(f'<model name="car{i}"><pose>{x} {car_y(c, 0)} 0.05 0 0 {d*math.pi/2}</pose><link name="l"><gravity>false</gravity><inertial><mass>900</mass><inertia><ixx>300</ixx><iyy>900</iyy><izz>1000</izz></inertia></inertial>{body(COL[i % 6])}</link><plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"><initial_linear>{v} 0 0</initial_linear></plugin></model>')
    for i, c in enumerate(sc.get('vehicles', [])):      # car_mover 가 위치를 정해 준다. 충돌은 거리로 판정
        x, y, a = car_pose(c, 0); o.append(f'<model name="veh{i}"><static>true</static><pose>{x} {y} {ground(x, y)+.03} 0 0 {a}</pose><link name="l">{body(COL[(i*5+2) % 6], False)}</link></model>')
    if sc['signal']:
        for i, (x, y) in enumerate(sc['signal']['pos']):
            o.append(f'<model name="pole{i}"><static>true</static><pose>{x} {y} 0 0 0 0</pose><link name="l"><collision name="c"><pose>0 0 1.5 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>3</length></cylinder></geometry></collision><visual name="v"><pose>0 0 1.5 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>3</length></cylinder></geometry><material><diffuse>0.3 0.3 0.32 1</diffuse></material></visual><visual name="b"><pose>0 0 2.8 0 0 0</pose><geometry><box><size>0.22 0.34 0.72</size></box></geometry><material><diffuse>0.08 0.08 0.09 1</diffuse></material></visual></link></model>')
            for k, z, e in (('red', 2.95, '1 0.05 0.05'), ('green', 2.65, '0.05 1 0.25')): o.append(f'<model name="lamp_{k}{i}"><static>true</static><pose>{x} {y} {z if k == "red" else -5} 0 0 0</pose><link name="l"><visual name="v"><geometry><box><size>0.26 0.24 0.24</size></box></geometry><material><ambient>{e} 1</ambient><diffuse>{e} 1</diffuse><emissive>{e} 1</emissive></material></visual></link></model>')
    for i, w in enumerate(sc['people']):
        move = len(w) > 1 and math.dist(w[0][1:], w[-1][1:]) > .1; pts = []; yaw = 0
        W = list(w)
        if W[0][0] > 0: W.insert(0, (0., *W[0][1:]))
        W[-1][0] < 899 and W.append((900., *W[-1][1:]))
        for k, p in enumerate(W):        # 방향이 바뀌는 점은 짧게 돌게 두 번 넣는다
            q = W[k+1] if k+1 < len(W) else p; n = math.dist(p[1:], q[1:]); ny = math.atan2(q[2]-p[2], q[1]-p[1]) if n > 5e-4 else yaw
            if k == 0 and n < 5e-4 and len(W) > 2: ny = math.atan2(W[2][2]-p[2], W[2][1]-p[1])
            if k and abs(math.remainder(ny-yaw, 2*math.pi)) > .05: pts.append((p[0], p[1], p[2], yaw)); pts.append((p[0]+.25, p[1]+(q[1]-p[1])*min(1, .25/max(.26, q[0]-p[0])), p[2]+(q[2]-p[2])*min(1, .25/max(.26, q[0]-p[0])), yaw+math.remainder(ny-yaw, 2*math.pi)))
            else: pts.append((p[0], p[1], p[2], ny if k == 0 else yaw))
            yaw = pts[-1][3]
        wp = ''.join(f'<waypoint><time>{t:.3f}</time><pose>{x:.4f} {y:.4f} {1.0+ground(x, y):.3f} 0 0 {a:.4f}</pose></waypoint>' for t, x, y, a in pts); an = 'walk' if move else 'stand'; fl = f'{act}/{an}_{i % 5}.dae'; fl = fl if os.path.exists(fl) else f'{act}/{an}.dae'
        o.append(f'<actor name="person{i}"><skin><filename>{fl}</filename><scale>1.0</scale></skin><animation name="{an}"><filename>{act}/{an}.dae</filename><interpolate_x>{"true" if move else "false"}</interpolate_x></animation><script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start><trajectory id="0" type="{an}">{wp}</trajectory></script></actor>')
    return base.replace('<!--SCENARIO-->', '\n'.join(o))
if __name__ == '__main__':
    from ament_index_python.packages import get_package_share_directory as share
    p = share('ranger_delivery_nav'); n, seed, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]; os.makedirs(out, exist_ok=True); sc = build_cnu(seed, f'{p}/maps/cnu') if n == 'cnu' else build(n, seed)
    json.dump(sc, open(f'{out}/scene.json', 'w'), ensure_ascii=False); open(f'{out}/scene.sdf', 'w').write(sdf(sc, open(f"{p}/worlds/{'cnu' if n == 'cnu' else 'campus'}.sdf").read(), f'{p}/meshes/actor')); print(sc['title'], len(sc['people']), '명', len(sc['boxes']), '개')
