import os
import cv2
import numpy as np

D = os.path.dirname(os.path.abspath(__file__))
N = 12
X0 = -1.0
STEP = 1.0
SIZE = 0.36
PPM = 400
L = N * STEP

d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
img = np.full((int(L * PPM), int(L * PPM)), 255, np.uint8)
m = int(SIZE * PPM)
lines = ['name: simulation', 'frame_id: map', 'dict: 4X4_1000', 'default_size: %g' % SIZE, 'markers:']
for iy in range(N):
    for ix in range(N):
        i = iy * N + ix
        x = X0 + ix * STEP
        y = X0 + iy * STEP
        cx = int(round((x - X0 + STEP / 2) * PPM))
        cy = int(round((L - (y - X0 + STEP / 2)) * PPM))
        if hasattr(cv2.aruco, 'generateImageMarker'):
            marker = cv2.aruco.generateImageMarker(d, i, m)
        else:
            marker = cv2.aruco.drawMarker(d, i, m)
        img[cy - m // 2:cy - m // 2 + m, cx - m // 2:cx - m // 2 + m] = marker
        lines += ['  - id: %d' % i, '    pose:', '      x: %g' % x, '      y: %g' % y]

os.makedirs(D + '/map', exist_ok=True)
open(D + '/map/simulation.yaml', 'w').write('\n'.join(lines) + '\n')

md = D + '/models/aruco_map'
os.makedirs(md, exist_ok=True)
cv2.imwrite(md + '/aruco_map.png', img)
open(md + '/model.config', 'w').write('''<?xml version="1.0"?>
<model><name>aruco_map</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>
''')
c = X0 - STEP / 2 + L / 2
open(md + '/model.sdf', 'w').write('''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="aruco_map">
    <static>true</static>
    <pose>%g %g 0.002 0 0 0</pose>
    <link name="link">
      <visual name="visual">
        <cast_shadows>false</cast_shadows>
        <geometry><plane><normal>0 0 1</normal><size>%g %g</size></plane></geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <pbr><metal><albedo_map>model://aruco_map/aruco_map.png</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
''' % (c, c, L, L))
print('map: %d markers, x,y in [%g, %g]' % (N * N, X0, X0 + (N - 1) * STEP))
