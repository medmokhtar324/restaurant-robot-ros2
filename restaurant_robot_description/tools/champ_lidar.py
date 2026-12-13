"""Usage : python3 champ_lidar.py  (pip install trimesh rtree)
Champ libre du LiDAR RS-119 : rayons horizontaux depuis le centre de l'enveloppe LiDAR,
intersectes avec TOUS les visuels du robot (repere base_link). Distance au premier impact par azimut."""
import numpy as np, trimesh
import os
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes') + '/'
parts = []
for f, off in [('base_blanc', (0, 0, 0)), ('base_noir', (0, 0, 0)), ('base_gris', (0, 0, 0)), ('base_led', (0, 0, 0)), ('base_rouge', (0, 0, 0)),
               ('left_wheel', (0, .21, 0)), ('right_wheel', (0, -.21, 0)), ('left_suspension', (0, .21, 0)), ('right_suspension', (0, -.21, 0))]:
    m = trimesh.load(D + f + '.stl'); m.apply_translation(off); parts.append(m)
for sx in (1, -1):
    for sy in (1, -1):
        m = trimesh.load(D + 'caster.stl'); m.apply_translation((sx * .2, sy * .15, -0.05)); parts.append(m)
M = trimesh.util.concatenate(parts)
res = []
for zc in (0.075, 0.09, 0.105):           # base_link z : enveloppe LiDAR z CAO 0.135..0.195 -> base_link 0.06..0.12
    o = np.array([0.2, 0.0, zc])
    az = np.radians(np.arange(-180, 180, 1.0))
    dirs = np.c_[np.cos(az), np.sin(az), np.zeros_like(az)]
    orig = np.repeat(o[None], len(az), 0) + dirs * 0.045   # depart hors de l'enveloppe du LiDAR (rayon ~40 mm)
    loc, idx, _ = M.ray.intersects_location(orig, dirs, multiple_hits=False)
    d = np.full(len(az), np.inf)
    for p, i in zip(loc, idx):
        d[i] = min(d[i], np.linalg.norm(p - o))
    res.append(d)
    free = np.degrees(az[d > 1.0])
    print(f'z_base_link={zc}: secteurs libres (> 1 m) :', end=' ')
    # regrouper les azimuts libres en intervalles
    s = None; prev = None; out = []
    for a in free:
        if s is None: s = a
        elif a - prev > 1.5: out.append((s, prev)); s = a
        prev = a
    if s is not None: out.append((s, prev))
    print(out)
    blocked = [(round(np.degrees(a)), round(x, 3)) for a, x in zip(az, d) if x <= 1.0 and abs(np.degrees(a)) < 120]
    print('   obstruction a moins de 1 m (azimut, distance) dans +/-120 deg :', blocked[:40], '...' if len(blocked) > 40 else '')
