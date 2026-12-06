import os
import sys
import json
import math
import random

D = os.path.dirname(os.path.abspath(__file__))
engine = os.environ.get('CLOVER2_GZ_SIM_RENDER_ENGINE', '')
if engine == '':
    engine = 'ogre2'

w = '''<?xml version="1.0" encoding="UTF-8" ?>
<sdf version="1.9">
  <world name="clover2_aruco">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands" />
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster" />
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact" />
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu" />
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure" />
    <plugin filename="gz-sim-air-speed-system" name="gz::sim::systems::AirSpeed" />
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench" />
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat" />
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer" />
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>%s</render_engine></plugin>
    <physics type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
      <dart><collision_detector>bullet</collision_detector></dart>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic" />
    <scene>
      <grid>false</grid>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.904 0.904 0.904 1</diffuse>
      <specular>0.271 0.271 0.271 1</specular>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <pose>0 0 -0.05 0 0 0</pose>
          <geometry><box><size>100 100 0.1</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.35 0.45 0.3 1</ambient><diffuse>0.35 0.45 0.3 1</diffuse><specular>0 0 0 1</specular></material>
        </visual>
      </link>
    </model>
    <include><uri>model://aruco_map</uri><name>aruco_map</name></include>
''' % engine
if len(sys.argv) > 1:
    seed = int(sys.argv[1])
else:
    seed = random.randint(0, 10 ** 9)
random.seed(seed)
LO, HI = 0.5, 8.5
while True:
    L = random.uniform(5, 10)
    a = random.uniform(-math.pi, math.pi)
    x0, y0 = random.uniform(LO, HI), random.uniform(LO, HI)
    x2, y2 = x0 + L * math.cos(a), y0 + L * math.sin(a)
    t = random.uniform(1 / L, 1 - 1 / L)
    P = [(x0, y0), (x0 + t * (x2 - x0), y0 + t * (y2 - y0)), (x2, y2)]
    good = True
    for x, y in P:
        if not (LO <= x <= HI and LO <= y <= HI and math.hypot(x, y) > 2.5):
            good = False
    if good:
        break
COLORS = ['black', 'brown', 'red']
STATE = {'black': 'исправен', 'brown': 'износ', 'red': 'дефект'}
while True:
    cols = []
    for _ in range(12):
        cols.append(random.choice(COLORS))
    if 'black' in cols and 'brown' in cols and 'red' in cols:
        break
SLOT = {1: (0.6, 1.2), 2: (-0.6, 1.2), 3: (-0.6, 0.9), 4: (0.6, 0.9)}
ref = {'seed': seed, 'frame_id': 'aruco_map', 'towers': [], 'wires': []}
ends = []
# без пересечений только если одно направление на всю программу
# по этому только так (((
face = a if random.random() < 0.5 else a + math.pi
for i, (x, y) in enumerate(P):
    yaw = math.atan2(math.sin(face), math.cos(face))
    c = math.cos(yaw)
    s = math.sin(yaw)
    w += '    <include><uri>model://lep_tower</uri><name>tower_%d</name><pose>%.4f %.4f 0 0 0 %.4f</pose></include>\n' % (i + 1, x, y, yaw)
    ins = []
    e = {}
    for n in range(1, 5):
        py, z = SLOT[n]
        col = cols[i * 4 + n - 1]
        ix = x - s * py
        iy = y + c * py
        iyaw = yaw
        if py > 0:
            iyaw = yaw + math.pi
        w += '    <include><uri>model://insulator_%s</uri><name>tower_%d_insulator_%d</name><pose>%.4f %.4f %.4f 0 0 %.4f</pose></include>\n' % (col, i + 1, n, ix, iy, z, iyaw)
        ins.append({'number': n, 'color': col, 'state': STATE[col]})
        e[n] = (ix, iy, z - 0.17)
    ends.append(e)
    ref['towers'].append({'id': i + 1, 'x': round(x, 4), 'y': round(y, 4), 'face_yaw': round(yaw, 4),
                          'face_dir': [round(c, 4), round(s, 4)], 'insulators': ins})
for i in range(2):
    w += '    <model name="span_%d_%d">\n      <static>true</static>\n      <link name="link">\n' % (i + 1, i + 2)
    for n in range(1, 5):
        p = ends[i][n]
        q = ends[i + 1][n]
        dx = q[0] - p[0]
        dy = q[1] - p[1]
        dz = q[2] - p[2]
        l = math.sqrt(dx * dx + dy * dy + dz * dz)
        pitch = math.acos(dz / l)
        wyaw = math.atan2(dy, dx)
        mx = (p[0] + q[0]) / 2
        my = (p[1] + q[1]) / 2
        mz = (p[2] + q[2]) / 2
        w += '        <visual name="wire_%d"><pose>%.4f %.4f %.4f 0 %.4f %.4f</pose><geometry><cylinder><radius>0.006</radius><length>%.4f</length></cylinder></geometry><material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse><specular>0.5 0.5 0.5 1</specular></material></visual>\n' % (n, mx, my, mz, pitch, wyaw, l)
        ref['wires'].append({'from': [i + 1, n], 'to': [i + 2, n],
                             'p': [round(p[0], 4), round(p[1], 4), round(p[2], 4)],
                             'q': [round(q[0], 4), round(q[1], 4), round(q[2], 4)]})
    w += '      </link>\n    </model>\n'

w += '''  </world>
</sdf>
'''
os.makedirs(D + '/worlds', exist_ok=True)
open(D + '/worlds/lep.sdf', 'w').write(w)
json.dump(ref, open(D + '/worlds/reference.json', 'w'), ensure_ascii=False, indent=1)
print('seed', seed)
for t in ref['towers']:
    line = 'tower %d (%.2f, %.2f) face %.0f deg:' % (t['id'], t['x'], t['y'], math.degrees(t['face_yaw']))
    for ins in t['insulators']:
        line += ' %d=%s' % (ins['number'], ins['color'])
    print(line)
