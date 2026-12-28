#!/usr/bin/env python3
"""건물 A -> 건물 B 보행로 월드를 만든다.
meshes/*.obj(질감 포함), worlds/campus.sdf(보행자 없는 기본 월드), maps/walkway.json(통행 가능 구역)
좌표: x 동쪽, y 북쪽 [m]. 로봇 출발점 (0,0), 도착점 (46,31)."""
import json, math, os, sys
import cv2, numpy as np
P = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
MESH = os.path.join(P, 'meshes', 'campus'); [os.makedirs(d, exist_ok=True) for d in (MESH, f'{P}/worlds', f'{P}/maps')]
rng = np.random.default_rng(7)

# 통행 가능 구역 (x0, y0, x1, y1). 사람이 지도 위에 보도를 칠하는 작업에 해당한다
WALK = dict(plaza_a=(-3, -5, 3, 5), w1=(3, -1.6, 26, 1.6), cross1=(26, -1.6, 32, 1.6), w1b=(32, -1.6, 47.6, 1.6), w2=(44.4, 1.6, 47.6, 28), plaza_b=(40, 28, 52, 34),
            d1=(12.4, -15.6, 15.6, -1.6), d2=(15.6, -15.6, 26, -12.4), cross2=(26, -15.6, 32, -12.4), d3=(32, -15.6, 47.6, -12.4), d4=(44.4, -12.4, 47.6, -1.6))
ROAD = (26, -45, 32, 50)
# 건물 (이름, x0, y0, x1, y1, 높이, 벽 색)
BLD = [('a', -15, -11, -3, 11, 13.2, (150, 172, 196)), ('b', 34, 34, 58, 50, 16.5, (196, 200, 204)), ('c', 5, 7, 24, 20, 9.9, (120, 140, 176)),
       ('d', 52, -9, 66, 14, 13.2, (178, 190, 200)), ('e', 0, -36, 23, -21, 9.9, (164, 176, 186)), ('f', 35, 6, 41, 24, 6.6, (140, 156, 180)), ('g', 34, -36, 56, -21, 13.2, (170, 180, 186))]
TREE = [(6, 3.3), (12, 3.3), (18, 3.3), (24, 3.5), (6, -3.4), (10, -3.6), (19, -3.4), (24, -3.4), (34.5, 3.4), (40, 3.4), (35, -3.4), (40, -3.4), (42.6, 7), (49.4, 5), (42.8, 14), (49.6, 13), (42.8, 21), (49.6, 21),
        (10.6, -8), (17.6, -8), (10.6, -14), (20, -10.6), (22, -17.5), (35, -10.6), (41, -10.6), (36, -17.4), (43, -17.6), (49.6, -8), (49.6, -13), (-1.5, 7.5), (-1.5, -7.5), (54.5, 30), (37.5, 30.5)]
LAMP = [(9, 2.1), (21, 2.1), (37, -2.1), (43.9, 10), (48.1, 17), (43.9, 24.5), (16.1, -6), (11.9, -11), (21, -11.9), (38, -11.9), (48.1, -6.5)]
BENCH = [(15.5, 2.15, 0), (38, 2.15, 0), (48.2, 9, math.pi/2)]
BOLL = [(25.3, y) for y in (-1.45, 1.45)]+[(32.7, y) for y in (-1.45, 1.45)]+[(25.3, y-14) for y in (-1.45, 1.45)]+[(32.7, y-14) for y in (-1.45, 1.45)]
CAR = [(33.2, 12, math.pi/2, '0.75 0.78 0.80'), (24.8, -24, math.pi/2, '0.20 0.30 0.52'), (33.2, 19, math.pi/2, '0.55 0.12 0.12')]

def png(n, a): cv2.imwrite(f'{MESH}/{n}.png', np.clip(a, 0, 255).astype('u1'))
def noise(h, w, s, k=1.): return cv2.GaussianBlur(rng.normal(0, 1, (h, w)), (0, 0), k)*s*k*1.8
# 질감 (BGR)
S = 512
g = np.full((S, S, 3), (58, 118, 92), float); g += noise(S, S, 13)[..., None]+noise(S, S, 5, 9)[..., None]; png('grass', g)
a = np.full((S, S, 3), (84, 80, 78), float)+noise(S, S, 12, .8)[..., None]; png('asphalt', a)
t = np.zeros((S, S, 3)); bh, bw = 32, 64
for r in range(S//bh):
    for c in range(-1, S//bw+1):
        x = c*bw+(r % 2)*bw//2; col = np.array((150, 164, 178))+rng.normal(0, 8); t[r*bh+1:(r+1)*bh-1, max(0, x+1):max(0, x+bw-1)] = col
t[t.sum(2) == 0] = (112, 120, 128); png('paving', t+noise(S, S, 5)[..., None])
for n, *_, c in BLD:
    f = np.full((S, S, 3), c, float); f[:14] *= .82
    for cx in (128, 384):
        cv2.rectangle(f, (cx-92, 120), (cx+92, 400), (92, 84, 78), -1)
        for k in range(280): f[120+k, cx-82:cx+82] = np.array((178, 150, 118))*(.62+.4*k/280)
        f[120:400, cx-3:cx+3] = (92, 84, 78); f[395:408, cx-100:cx+100] = (210, 212, 214)
    png('wall_'+n, f+noise(S, S, 3)[..., None])
d = np.full((S, S, 3), (96, 88, 80), float); d[30:, 24:248] = (170, 146, 112); d[30:, 264:488] = (170, 146, 112); d[250:300, 232:240] = d[250:300, 272:280] = (220, 220, 220); png('door', d)

class Obj:
    """삼각형 메시 하나와 질감 하나"""
    def __init__(s): s.v, s.t, s.n, s.f = [], [], [], []
    def quad(s, p, uv, n):
        b = len(s.v)+1; s.v += p; s.t += uv; s.n.append(n); k = len(s.n); s.f += [(b, b+1, b+2, k), (b, b+2, b+3, k)]
    def flat(s, x0, y0, x1, y1, z, m=2.): s.quad([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)], [(x0/m, y0/m), (x1/m, y0/m), (x1/m, y1/m), (x0/m, y1/m)], (0, 0, 1))
    def walls(s, x0, y0, x1, y1, h, mw=5.5, mh=3.3, z=0):
        for (ax, ay), (bx, by), n in (((x0, y0), (x1, y0), (0, -1, 0)), ((x1, y0), (x1, y1), (1, 0, 0)), ((x1, y1), (x0, y1), (0, 1, 0)), ((x0, y1), (x0, y0), (-1, 0, 0))):
            u = round(math.hypot(bx-ax, by-ay)/mw); s.quad([(ax, ay, z), (bx, by, z), (bx, by, h), (ax, ay, h)], [(0, 0), (u, 0), (u, h/mh), (0, h/mh)], n)
    def save(s, name, tex=None, kd=(1, 1, 1)):
        open(f'{MESH}/{name}.mtl', 'w').write(f'newmtl {name}\nKa 1 1 1\nKd {kd[0]} {kd[1]} {kd[2]}\nKs 0.02 0.02 0.02\nNs 5\n'+(f'map_Kd {tex}.png\n' if tex else ''))
        with open(f'{MESH}/{name}.obj', 'w') as o:
            o.write(f'mtllib {name}.mtl\n'+''.join('v %.3f %.3f %.3f\n' % p for p in s.v)+''.join('vt %.3f %.3f\n' % p for p in s.t)+''.join('vn %.3f %.3f %.3f\n' % p for p in s.n)+f'usemtl {name}\n'
                    +''.join(f'f {a}/{a}/{k} {b}/{b}/{k} {c}/{c}/{k}\n' for a, b, c, k in s.f))
names = []
def out(o, n, tex=None, kd=(1, 1, 1)): o.save(n, tex, kd); names.append(n)
o = Obj(); [o.flat(x, y, x+20, y+20, 0, 4) for x in range(-40, 90, 20) for y in range(-60, 70, 20)]; out(o, 'ground', 'grass')
o = Obj(); [o.flat(ROAD[0], y, ROAD[2], y+5, .012, 3) for y in range(ROAD[1], ROAD[3], 5)]; out(o, 'road', 'asphalt')
o = Obj(); [o.flat(*r, .020, 2) for n, r in WALK.items() if 'cross' not in n]; out(o, 'walk', 'paving')
o = Obj()
for n in ('cross1', 'cross2'):
    x0, y0, x1, y1 = WALK[n]; y = y0+.1
    while y < y1-.3: o.flat(x0+.3, y, x1-.3, y+.4, .022); y += .75
for y in range(-44, 50, 4):
    if not any(WALK[c][1]-3 < y+1 < WALK[c][3]+3 for c in ('cross1', 'cross2')): o.flat(28.93, y, 29.07, y+2, .022)
out(o, 'paint', kd=(.93, .93, .90))
o = Obj()
for n, r in WALK.items():     # 보도 가장자리 띠 (높이 차이 없음)
    if 'cross' in n: continue
    x0, y0, x1, y1 = r; hor = x1-x0 > y1-y0
    if n.startswith('plaza'): continue
    [o.flat(x0, y, x1, y+.12, .021) if hor else o.flat(y, y0, y+.12, y1, .021) for y in ((y0, y1-.12) if hor else (x0, x1-.12))]
out(o, 'edge', kd=(.60, .59, .56))
for n, x0, y0, x1, y1, h, c in BLD: o = Obj(); o.walls(x0, y0, x1, y1, h); out(o, 'bld_'+n, 'wall_'+n)
o = Obj(); [(o.flat(x0-.3, y0-.3, x1+.3, y1+.3, h+.3), o.walls(x0-.3, y0-.3, x1+.3, y1+.3, h+.3, z=h-.25)) for _, x0, y0, x1, y1, h, _ in BLD]; out(o, 'roof', kd=(.45, .46, .48))
o = Obj(); o.quad([(-2.95, -1.5, 0), (-2.95, 1.5, 0), (-2.95, 1.5, 2.6), (-2.95, -1.5, 2.6)], [(0, 0), (1, 0), (1, 1), (0, 1)], (1, 0, 0)); o.quad([(44.5, 33.95, 0), (47.5, 33.95, 0), (47.5, 33.95, 2.6), (44.5, 33.95, 2.6)], [(0, 0), (1, 0), (1, 1), (0, 1)], (0, -1, 0)); out(o, 'doors', 'door')
def ball(o, cx, cy, cz, r, n=8):
    p = [[(cx+r*j*math.cos(a)*math.sin(b), cy+r*j*math.sin(a)*math.sin(b), cz+.85*r*j*math.cos(b)) for a in np.linspace(0, 2*math.pi, n+1)] for b, j in zip(np.linspace(0, math.pi, n//2+2), 1+.10*rng.normal(size=n//2+2))]
    for i in range(len(p)-1):
        for k in range(n):
            q = [p[i][k], p[i+1][k], p[i+1][k+1], p[i][k+1]]; m = np.mean(q, 0)-(cx, cy, cz); m /= np.linalg.norm(m)+1e-9; o.quad(q, [(0, 0)]*4, tuple(m))
for k, kd in enumerate(((.20, .42, .16), (.28, .50, .20), (.36, .52, .18))):
    o = Obj()
    for i, (x, y) in enumerate(TREE):
        s = .85+.3*((i*37) % 10)/10
        for dx, dy, dz, r in ((0, 0, 3.6, 1.15), (.6, .3, 3.0, .85), (-.5, .5, 3.1, .85), (.1, -.65, 3.0, .85), (0, .1, 4.5, .75))[k::3]: ball(o, x+dx*s, y+dy*s, dz*s+.4, r*s)
    out(o, f'leaf{k}', kd=kd)

B = lambda a, b, c: f'<box><size>{a} {b} {c}</size></box>'; C = lambda r, l: f'<cylinder><radius>{r}</radius><length>{l}</length></cylinder>'
w, k = [], [0]
def mdl(shape, x, y, z, c, yaw=0, col=True):
    k[0] += 1; q = f'<ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>'
    w.append(f'<model name="m{k[0]}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose><link name="l"><visual name="v"><geometry>{shape}</geometry><material>{q}</material></visual>'+(f'<collision name="c"><geometry>{shape}</geometry></collision>' if col else '')+'</link></model>')
for x, y in TREE: mdl(C(.13, 3.2), x, y, 1.6, '0.40 0.30 0.21')
for x, y in LAMP: mdl(C(.06, 4.2), x, y, 2.1, '0.25 0.27 0.30'); mdl(B(.5, .22, .10), x, y, 4.2, '0.92 0.90 0.78', col=False)
for x, y, a in BENCH: mdl(B(1.6, .42, .07), x, y, .44, '0.55 0.38 0.22', a); mdl(B(1.5, .30, .40), x, y, .20, '0.35 0.36 0.38', a)
for x, y in BOLL: mdl(C(.07, .85), x, y, .425, '0.86 0.55 0.10')
for x, y, a, c in CAR: mdl(B(4.3, 1.75, .62), x, y, .60, c, a); mdl(B(2.2, 1.6, .55), x, y, 1.16, '0.14 0.17 0.20', a); [mdl(C(.32, 1.8), x-1.35*s*math.sin(a)*0+1.35*s*math.cos(a), y+1.35*s*math.sin(a), .32, '0.06 0.06 0.06', a, col=False) if 0 else mdl(B(.62, 1.8, .60), x+1.35*s*math.cos(a), y+1.35*s*math.sin(a), .31, '0.06 0.06 0.06', a, col=False) for s in (-1, 1)]
mesh = ''.join(f'<visual name="{n}"><geometry><mesh><uri>package://ranger_delivery_nav/meshes/campus/{n}.obj</uri></mesh></geometry></visual>' for n in names)
cols = ''.join(f'<collision name="c{n}"><pose>{(x0+x1)/2} {(y0+y1)/2} {h/2} 0 0 0</pose><geometry>{B(x1-x0, y1-y0, h)}</geometry></collision>' for n, x0, y0, x1, y1, h, _ in BLD)
plug = ''.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>' for f, n in (('physics', 'Physics'), ('user-commands', 'UserCommands'), ('scene-broadcaster', 'SceneBroadcaster'), ('imu', 'Imu'), ('navsat', 'NavSat'), ('contact', 'Contact')))
open(f'{P}/worlds/campus.sdf', 'w').write(f'''<?xml version="1.0"?><sdf version="1.9"><world name="campus"><physics name="p" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
{plug}<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>36.3665</latitude_deg><longitude_deg>127.3445</longitude_deg><elevation>60</elevation><heading_deg>0</heading_deg></spherical_coordinates>
<scene><ambient>0.55 0.56 0.60 1</ambient><background>0.62 0.78 0.93 1</background><shadows>true</shadows><sky></sky></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 30 0 0 0</pose><diffuse>1.0 0.96 0.88 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.45 0.40 -0.80</direction></light>
<model name="campus"><static>true</static><link name="l">{mesh}{cols}<collision name="floor"><geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry><surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision></link></model>
'''+'\n'.join(w)+'\n<!--SCENARIO-->\n</world></sdf>\n')
json.dump(dict(walk=WALK, road=ROAD, buildings=[b[:6] for b in BLD], start=[0, 0, 0], goal=[46, 31, math.pi/2]), open(f'{P}/maps/walkway.json', 'w'), indent=1)
print(len(names), 'meshes', k[0], 'models')
