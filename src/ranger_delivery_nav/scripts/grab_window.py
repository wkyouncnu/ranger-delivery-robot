#!/usr/bin/env python3
"""X11 창(이름에 RViz 포함)을 시뮬레이션 시각과 함께 저장: grab_window.py <출력 폴더> [fps]. rviz.rgb + rviz_t.npy + rviz_size.txt"""
import ctypes as C, sys, time, threading, numpy as np, rclpy
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
OUT, FPS = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 15.
X = C.CDLL('libX11.so.6'); vp, ul = C.c_void_p, C.c_ulong
class XImage(C.Structure): _fields_ = [('width', C.c_int), ('height', C.c_int), ('xoffset', C.c_int), ('format', C.c_int), ('data', vp), ('byte_order', C.c_int), ('unit', C.c_int), ('bit_order', C.c_int), ('pad', C.c_int), ('depth', C.c_int), ('bpl', C.c_int), ('bpp', C.c_int)]
X.XOpenDisplay.restype = vp; X.XOpenDisplay.argtypes = [C.c_char_p]; X.XDefaultRootWindow.restype = ul; X.XDefaultRootWindow.argtypes = [vp]; X.XGetImage.restype = C.POINTER(XImage); X.XGetImage.argtypes = [vp, ul, C.c_int, C.c_int, C.c_uint, C.c_uint, ul, C.c_int]; X.XDestroyImage.argtypes = [C.POINTER(XImage)]
X.XQueryTree.argtypes = [vp, ul, C.POINTER(ul), C.POINTER(ul), C.POINTER(C.POINTER(ul)), C.POINTER(C.c_uint)]; X.XFetchName.argtypes = [vp, ul, C.POINTER(C.c_char_p)]; X.XGetGeometry.argtypes = [vp, ul, C.POINTER(ul)]+[C.POINTER(C.c_int)]*2+[C.POINTER(C.c_uint)]*4
H = C.CFUNCTYPE(C.c_int, vp, vp)(lambda a, b: 0); X.XSetErrorHandler(H); d = X.XOpenDisplay(None)
def geo(w): r = ul(); x, y = C.c_int(), C.c_int(); W, Hh, b, dp = (C.c_uint() for _ in range(4)); X.XGetGeometry(d, w, r, x, y, W, Hh, b, dp); return W.value, Hh.value
def find(w):
    n = C.c_char_p(); X.XFetchName(d, w, n)
    if n.value and b'rviz' in n.value.lower() and geo(w)[0] > 400: return w
    a, b, ch, k = ul(), ul(), C.POINTER(ul)(), C.c_uint(); X.XQueryTree(d, w, a, b, ch, k)
    for i in range(k.value):
        r = find(ch[i])
        if r: return r
rclpy.init(); n = rclpy.create_node('grab'); now = [0.]; n.create_subscription(Clock, '/clock', lambda m: now.__setitem__(0, m.clock.sec+m.clock.nanosec*1e-9), qos_profile_sensor_data)
threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start(); w = None
while not w: w = find(X.XDefaultRootWindow(d)); time.sleep(.5)
time.sleep(2); W, Hh = geo(w); print('window', W, Hh, flush=True); open(f'{OUT}/rviz_size.txt', 'w').write(f'{W} {Hh}'); T = []; f = open(f'{OUT}/rviz.rgb', 'wb')
try:
    while rclpy.ok():
        t = time.time(); s = now[0]; i = X.XGetImage(d, w, 0, 0, W, Hh, 0xffffffff, 2)
        if i: a = np.ctypeslib.as_array(C.cast(i.contents.data, C.POINTER(C.c_ubyte)), (Hh, i.contents.bpl))[:, :W*4].reshape(Hh, W, 4)[:, :, 2::-1]; f.write(a.tobytes()); T.append(s); X.XDestroyImage(i)
        time.sleep(max(0, 1/FPS-(time.time()-t))); len(T) % 30 == 1 and np.save(f'{OUT}/rviz_t.npy', np.array(T))
except (KeyboardInterrupt, SystemExit): pass
finally: np.save(f'{OUT}/rviz_t.npy', np.array(T)); f.flush()
