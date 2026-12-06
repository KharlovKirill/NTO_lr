import os
import math
import time
import json
import signal
import subprocess
import threading
import cv2
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.duration import Duration
from clover2 import Clover2
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_matrix
import tf2_ros

DEBUG = os.environ.get('DEBUG')
DBG = '/tmp/lep_debug'
if DEBUG:
    os.makedirs(DBG, exist_ok=True)

SLOT = {1: (0.6, 1.2), 2: (-0.6, 1.2), 3: (-0.6, 0.9), 4: (0.6, 0.9)}
STATE = {'black': 'исправен', 'brown': 'износ', 'red': 'дефект'}

d = Clover2('lep_inspection')
log = d.get_logger()
buf = tf2_ros.Buffer()
tfl = tf2_ros.TransformListener(buf, d)
pub = d.create_publisher(String, '/insulators', 10)
pub_status = d.create_publisher(String, '/insulators/status', 10)

images = {}
image_times = {}
infos = {}
last_aruco = 0.0
stopping = False


def main_image_cb(msg):
    images['main_camera'] = msg
    image_times['main_camera'] = time.time()


def front_image_cb(msg):
    images['front_camera'] = msg
    image_times['front_camera'] = time.time()


def main_info_cb(msg):
    infos['main_camera'] = msg


def front_info_cb(msg):
    infos['front_camera'] = msg


def aruco_cb(msg):
    global last_aruco
    last_aruco = time.time()


d.create_subscription(Image, '/main_camera/camera/image_raw', main_image_cb, 1)
d.create_subscription(Image, '/front_camera/camera/image_raw', front_image_cb, 1)
d.create_subscription(CameraInfo, '/main_camera/camera/camera_info', main_info_cb, 1)
d.create_subscription(CameraInfo, '/front_camera/camera/camera_info', front_info_cb, 1)
d.create_subscription(PoseStamped, '/aruco_tracker/pose', aruco_cb, 10)


def status(s):
    log.info(s)
    pub_status.publish(String(data=s))


def finish():
    global stopping
    if stopping:
        return
    stopping = True
    status('stop: landing')
    d.land()
    time.sleep(1)
    os._exit(0)


def on_signal(sig, frm):
    threading.Thread(target=finish).start()


signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)


def go(x, y, z, yaw=float('nan'), speed=0.7, timeout=40):
    if stopping:
        time.sleep(1000)
    try:
        d.navigate('map', x=x, y=y, z=z, yaw=yaw, speed=speed).wait(timeout)
    except Exception as e:
        log.warn('navigate: %s' % e)
    t = time.time()
    while time.time() - t < 15:
        try:
            p = d.get_position('map')
            if math.hypot(p.x - x, p.y - y) < 0.1 and abs(p.z - z) < 0.1:
                break
        except Exception:
            pass
        time.sleep(0.2)
    time.sleep(2.0)


def frame(cam):
    t0 = time.time()
    while True:
        if cam in images and image_times[cam] > t0 and cam in infos:
            break
        time.sleep(0.03)
    msg = images[cam]
    try:
        tr = buf.lookup_transform('map', msg.header.frame_id, msg.header.stamp, Duration(seconds=0.5))
    except Exception:
        tr = buf.lookup_transform('map', msg.header.frame_id, Time())
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == 'rgb8':
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    else:
        img = img.copy()
    K = np.array(infos[cam].k).reshape(3, 3)
    q = tr.transform.rotation
    R = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
    pos = tr.transform.translation
    t = np.array([pos.x, pos.y, pos.z])
    return img, K, R, t


def proj(K, R, t, P):
    c = R.T @ (np.array(P, float) - t)
    if c[2] < 0.05:
        return None
    u = K[0, 0] * c[0] / c[2] + K[0, 2]
    v = K[1, 1] * c[1] / c[2] + K[1, 2]
    return u, v, c[2]


def ray(K, R, t, u, v, z):
    r = R @ np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0])
    if abs(r[2]) < 1e-6:
        return None
    s = (z - t[2]) / r[2]
    if s <= 0:
        return None
    return t + s * r


def tower_mask(img, guard=True):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(int)
    bg = np.median(gray)
    m = ((np.abs(gray - bg) > 6) & (gray > 40) & (hsv[:, :, 1] < 60)).astype(np.uint8)
    if guard:
        m[260:420, :160] = 0
        m[260:420, 480:] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return m


def survey():
    grid = np.zeros((140, 140))
    k = 0
    for gy in [1.0, 4.5, 8.0]:
        if k % 2 == 0:
            xs_list = [1.0, 4.5, 8.0]
        else:
            xs_list = [8.0, 4.5, 1.0]
        for gx in xs_list:
            go(gx, gy, 4.0, 0.0, speed=1.0)
            for _ in range(3):
                img, K, R, t = frame('main_camera')
                m = tower_mask(img)
                ys, xs = np.nonzero(m)
                for u, v in zip(xs, ys):
                    p = ray(K, R, t, u, v, 1.0)
                    if p is None:
                        continue
                    if 0 < p[0] < 9 and 0 < p[1] < 9:
                        grid[int((p[0] + 2.0) / 0.1), int((p[1] + 2.0) / 0.1)] += 1
                if DEBUG:
                    cv2.imwrite('%s/survey_%d.png' % (DBG, k), np.hstack([img, cv2.cvtColor(m * 255, cv2.COLOR_GRAY2BGR)]))
            k += 1
    grid = cv2.GaussianBlur(grid, (0, 0), 3)
    if DEBUG:
        cv2.imwrite(DBG + '/grid.png', (255 * grid / grid.max()).astype(np.uint8))
    towers = []
    top = grid.max()
    for _ in range(3):
        i, j = np.unravel_index(np.argmax(grid), grid.shape)
        if grid[i, j] < 0.1 * top:
            break
        towers.append(np.array([i * 0.1 - 2.0 + 0.05, j * 0.1 - 2.0 + 0.05]))
        grid[max(0, i - 8):i + 9, max(0, j - 8):j + 9] = 0
    s = 'survey towers:'
    for e in towers:
        s += ' (%.2f, %.2f)' % (e[0], e[1])
    status(s)
    return towers


def refine(e):
    for it in range(4):
        go(e[0], e[1], 2.8, 0.0, speed=0.6)
        found = []
        for _ in range(4):
            img, K, R, t = frame('main_camera')
            m = tower_mask(img, False)
            q = proj(K, R, t, (e[0], e[1], 1.0))
            if q is None:
                continue
            rad = 0.7 * K[0, 0] / q[2]
            ys, xs = np.nonzero(m)
            near = (xs - q[0]) ** 2 + (ys - q[1]) ** 2 < rad * rad
            if near.sum() > 100:
                p = ray(K, R, t, xs[near].mean(), ys[near].mean(), 1.0)
                if p is not None and np.linalg.norm(p[:2] - e) < 1.0:
                    found.append(p[:2])
            if DEBUG:
                cv2.imwrite('%s/refine_%.1f_%.1f_%d.png' % (DBG, e[0], e[1], it), np.hstack([img, cv2.cvtColor(m * 255, cv2.COLOR_GRAY2BGR)]))
        if len(found) > 0:
            e = np.mean(found, axis=0)
    return e


def classify(img, u, v, rx, ry):
    H, W = img.shape[:2]
    x0 = int(max(0, u - rx))
    x1 = int(min(W, u + rx + 1))
    y0 = int(max(0, v - ry))
    y1 = int(min(H, v + ry + 1))
    if x1 <= x0 or y1 <= y0:
        return {'red': 0, 'brown': 0, 'black': 0, 'blue': 0}
    hsv = cv2.cvtColor(img[y0:y1, x0:x1], cv2.COLOR_BGR2HSV).astype(int)
    h = hsv[:, :, 0]
    s = hsv[:, :, 1]
    v = hsv[:, :, 2]
    colored = (s > 110) & (v > 50)
    return {'red': int(np.sum(colored & ((h < 6) | (h > 170)) & (v > 140))),
            'brown': int(np.sum(colored & (h >= 4) & (h <= 25) & (v <= 140))),
            'black': int(np.sum((v < 35) & (s < 120))),
            'blue': int(np.sum((h > 100) & (h < 130) & (s > 100) & (v > 30)))}


def inspect(c, dl, p, side):
    blue = {1: 0, -1: 0}
    votes = {}
    for lat in [-1, 1]:
        for z in [1.2, 0.9]:
            votes[(lat, z)] = {'red': 0, 'brown': 0, 'black': 0}
    for s in [-1, 1]:
        vp = c + dl * s * 1.3 + p * side * 1.5
        yaw = math.atan2(c[1] - vp[1], c[0] - vp[0])
        go(vp[0], vp[1], 1.1, yaw, speed=0.5)
        for k in range(5):
            img, K, R, t = frame('front_camera')
            dbg = img.copy()
            q = proj(K, R, t, (c[0] + dl[0] * s * 0.24, c[1] + dl[1] * s * 0.24, 0.6))
            if q is not None:
                r = max(4, int(0.12 * K[0, 0] / q[2]))
                blue[s] += classify(img, q[0], q[1], r, r)['blue']
                cv2.rectangle(dbg, (int(q[0] - r), int(q[1] - r)), (int(q[0] + r), int(q[1] + r)), (255, 255, 0), 1)
            for lat in [-1, 1]:
                for z in [1.2, 0.9]:
                    P = (c[0] + p[0] * lat * 0.6, c[1] + p[1] * lat * 0.6, z - 0.095)
                    q = proj(K, R, t, P)
                    if q is None:
                        continue
                    rx = max(3, int(0.1 * K[0, 0] / q[2]))
                    ry = max(3, int(0.12 * K[0, 0] / q[2]))
                    cnt = classify(img, q[0], q[1], rx, ry)
                    for col in ['red', 'brown', 'black']:
                        votes[(lat, z)][col] += cnt[col]
                    cv2.rectangle(dbg, (int(q[0] - rx), int(q[1] - ry)), (int(q[0] + rx), int(q[1] + ry)), (0, 255, 0), 1)
            if DEBUG and k == 0:
                cv2.imwrite('%s/inspect_%.1f_%.1f_%d.png' % (DBG, c[0], c[1], s), dbg)
    if blue[1] >= blue[-1]:
        face = dl
    else:
        face = -dl
    right = np.array([-face[1], face[0]])
    res = {}
    for n in range(1, 5):
        py, z = SLOT[n]
        if np.dot(right * py, p) > 0:
            lat = 1
        else:
            lat = -1
        best = 'black'
        best_cnt = 0
        for col in ['red', 'brown', 'black']:
            if votes[(lat, z)][col] > best_cnt:
                best = col
                best_cnt = votes[(lat, z)][col]
        res[n] = best
    log.info('blue %s votes %s' % (blue, votes))
    return face, res


def main():
    time.sleep(2)
    subprocess.run(['ros2', 'param', 'set', '/mavros/param', 'EKF2_HGT_REF', '3'], capture_output=True, timeout=20)
    subprocess.run(['ros2', 'param', 'set', '/mavros/param', 'EKF2_RNG_CTRL', '0'], capture_output=True, timeout=20)
    time.sleep(3)

    status('takeoff')
    t = time.time()
    while time.time() - t < 120 and not buf.can_transform('odom', 'base_link', Time()):
        time.sleep(0.5)
    for _ in range(5):
        try:
            d.navigate('base_link', z=1.0, speed=0.5).wait(30)
            break
        except Exception as e:
            log.warn('takeoff: %s' % e)
            time.sleep(3)
    t = time.time()
    ok = 0
    while time.time() - t < 30 and ok < 30:
        if time.time() - last_aruco < 0.3 and buf.can_transform('map', 'base_link', Time()):
            ok += 1
        else:
            ok = 0
        time.sleep(0.1)
    time.sleep(1)
    p = d.get_position('map')
    go(p.x, p.y, 1.0, speed=0.3)

    status('survey')
    cand = survey()
    status('refine %d towers' % len(cand))
    towers = []
    for e in cand:
        towers.append(refine(e))
    for e in towers:
        status('tower at %.3f %.3f' % (e[0], e[1]))

    if len(towers) >= 2:
        a, b = 0, 0
        best = -1
        for i in range(len(towers)):
            for j in range(len(towers)):
                dist = np.linalg.norm(towers[i] - towers[j])
                if dist > best:
                    best = dist
                    a, b = i, j
        if np.linalg.norm(towers[a]) > np.linalg.norm(towers[b]):
            a, b = b, a
        first = towers[a]
        dl = (towers[b] - first) / np.linalg.norm(towers[b] - first)
        towers.sort(key=lambda e: np.dot(e - first, dl))
    else:
        dl = np.array([1.0, 0.0])
    p = np.array([-dl[1], dl[0]])
    if np.dot(-towers[0], p) > 0:
        side = 1
    else:
        side = -1

    start = towers[0] - dl * 1.3 + p * side * 1.5
    go(start[0], start[1], 2.2, speed=0.8)
    for i in range(len(towers)):
        c = towers[i]
        status('inspect tower %d' % (i + 1))
        face, res = inspect(c, dl, p, side)
        for n in range(1, 5):
            rec = {'tower_id': i + 1,
                   'x': round(float(c[0]), 3),
                   'y': round(float(c[1]), 3),
                   'face': [round(float(face[0]), 3), round(float(face[1]), 3)],
                   'number': n,
                   'color': res[n],
                   'state': STATE[res[n]]}
            pub.publish(String(data=json.dumps(rec, ensure_ascii=False)))

    status('return')
    q = d.get_position('map')
    go(q.x, q.y, 2.2, speed=0.6)
    go(0.0, 0.0, 2.2, speed=1.0)
    go(0.0, 0.0, 1.0, speed=0.6)
    go(0.0, 0.0, 0.5, speed=0.3)
    status('land')
    d.land()
    time.sleep(5)
    status('done')
    os._exit(0)


main()
