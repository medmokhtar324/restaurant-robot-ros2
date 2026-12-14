#!/usr/bin/env python3
"""
Carte de REFERENCE (parfaite) d'un monde Gazebo, calculee a partir de la geometrie du fichier SDF.

    ros2 run restaurant_robot_navigation generer_carte_reference.py \
        ~/ros2_ws/src/restaurant_robot_gazebo/worlds/validation.world \
        ~/ros2_ws/src/restaurant_robot_navigation/maps/validation_reference

Sert a separer les erreurs de NAVIGATION (AMCL + Nav2) des erreurs de la carte SLAM : meme format que
map_saver_cli (.pgm + .yaml, mode trinary), repere map = repere du monde Gazebo.

- Geometries prises en compte : <collision> box et cylinder des modeles, y compris les modeles inclus
  (<include> model://nom, lus dans --modeles ; poses include/modele/link/collision,
  rotation autour de Z seulement), dont la hauteur recoupe la tranche [z_min, z_max] (par defaut
  0,05-1,3 m : au-dessus du sol, jusqu'a la hauteur du robot). Plans, maillages et spheres ignores.
- Une cellule est occupee si un point d'echantillonnage interieur (sur-echantillonnage 5 x 5) est dans
  un obstacle : avec une origine multiple de la resolution, les faces alignees sur la grille tombent
  exactement sur les bords de cellules.
- Libre : cellules accessibles depuis le point de depart (pose d'apparition) ; le reste est inconnu.
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage


def pose_of(el):
    """(x, y, z, yaw) de la balise <pose> fille de el (0 si absente)."""
    p = el.find('pose')
    if p is None or not (p.text or '').strip():
        return (0.0, 0.0, 0.0, 0.0)
    v = [float(t) for t in p.text.split()]
    v += [0.0] * (6 - len(v))
    if abs(v[3]) > 1e-6 or abs(v[4]) > 1e-6:
        raise ValueError(f'roulis/tangage non geres : {p.text}')
    return (v[0], v[1], v[2], v[5])


def compose(a, b):
    """Pose b exprimee dans a -> pose dans le monde (rotation autour de Z uniquement)."""
    c, s = math.cos(a[3]), math.sin(a[3])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], a[3] + b[3])


def modeles(sdf, dossiers_modeles):
    """(element <model>, pose monde, nom) : modeles du monde et modeles inclus (<include> model://...)."""
    racine = ET.parse(sdf).getroot()
    for modele in racine.iter('model'):
        yield modele, pose_of(modele), modele.get('name')
    for inc in racine.iter('include'):
        uri = inc.find('uri').text.strip()
        nom_modele = uri.split('model://', 1)[-1].strip('/')
        chemins = [os.path.join(d, nom_modele, 'model.sdf') for d in dossiers_modeles]
        chemin = next((c for c in chemins if os.path.isfile(c)), None)
        if chemin is None:
            raise SystemExit(f'modele introuvable : {uri} (cherche dans {dossiers_modeles})')
        modele = ET.parse(chemin).getroot().find('model')
        nom = inc.find('name').text.strip() if inc.find('name') is not None else nom_modele
        yield modele, compose(pose_of(inc), pose_of(modele)), nom


def formes(sdf, z_min, z_max, dossiers_modeles=()):
    """Liste de (type, pose monde, dimensions, nom) des collisions retenues."""
    out = []
    for modele, pm, nom in modeles(sdf, dossiers_modeles):
        for link in modele.findall('link'):
            pl = compose(pm, pose_of(link))
            for col in link.findall('collision'):
                pc = compose(pl, pose_of(col))
                g = col.find('geometry')
                box, cyl = g.find('box'), g.find('cylinder')
                if box is not None:
                    sx, sy, sz = (float(t) for t in box.find('size').text.split())
                    forme = ('box', pc, (sx, sy), sz)
                elif cyl is not None:
                    r, h = float(cyl.find('radius').text), float(cyl.find('length').text)
                    forme = ('cylinder', pc, (r,), h)
                else:
                    continue
                if pc[2] + forme[3] / 2 < z_min or pc[2] - forme[3] / 2 > z_max:
                    continue
                out.append(forme[:3] + (nom,))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('monde', help='fichier .world / .sdf')
    ap.add_argument('sortie', help='chemin de sortie sans extension (cree .pgm et .yaml)')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--z-min', type=float, default=0.05)
    ap.add_argument('--z-max', type=float, default=1.3)
    ap.add_argument('--depart', type=float, nargs=2, default=(0.0, 0.0), help='point libre de depart (x y)')
    ap.add_argument('--marge', type=float, default=0.2, help='marge autour des obstacles (m)')
    ap.add_argument('--modeles', nargs='*', default=None,
                    help='dossiers des modeles model:// (defaut : dossier models/ voisin du monde)')
    a = ap.parse_args()
    if a.modeles is None:
        a.modeles = [os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(a.monde))), 'models')]

    obj = formes(a.monde, a.z_min, a.z_max, a.modeles)
    if not obj:
        raise SystemExit('aucune geometrie retenue')
    # Emprise : boites englobantes des formes + marge, alignee sur la grille
    xs, ys = [], []
    for typ, p, dim, _ in obj:
        if typ == 'box':   # demi-etendues de la boite tournee de p[3] autour de Z
            c, s = abs(math.cos(p[3])), abs(math.sin(p[3]))
            ex, ey = (c * dim[0] + s * dim[1]) / 2, (s * dim[0] + c * dim[1]) / 2
        else:
            ex = ey = dim[0]
        xs += [p[0] - ex, p[0] + ex]
        ys += [p[1] - ey, p[1] + ey]
    r = a.resolution
    x0 = math.floor((min(xs) - a.marge) / r) * r
    y0 = math.floor((min(ys) - a.marge) / r) * r
    W = int(math.ceil((max(xs) + a.marge - x0) / r))
    H = int(math.ceil((max(ys) + a.marge - y0) / r))

    # Sur-echantillonnage 5 x 5 a l'interieur de chaque cellule
    k = 5
    off = (np.arange(k) + 0.5) / k * r
    gx = x0 + (np.arange(W)[:, None] * r + off[None, :]).ravel()
    gy = y0 + (np.arange(H)[:, None] * r + off[None, :]).ravel()
    X, Y = np.meshgrid(gx, gy)            # (H*k, W*k), ligne 0 = y minimal
    occ = np.zeros(X.shape, dtype=bool)
    for typ, p, dim, nom in obj:
        dx, dy = X - p[0], Y - p[1]
        c, s = math.cos(-p[3]), math.sin(-p[3])
        lx, ly = c * dx - s * dy, s * dx + c * dy
        if typ == 'box':
            occ |= (np.abs(lx) < dim[0] / 2 - 1e-9) & (np.abs(ly) < dim[1] / 2 - 1e-9)
        else:
            occ |= np.hypot(lx, ly) < dim[0] - 1e-9
    occ = occ.reshape(H, k, W, k).any(axis=(1, 3))

    # Libre = composante connexe (4-voisinage) contenant le point de depart
    cx, cy = int((a.depart[0] - x0) / r), int((a.depart[1] - y0) / r)
    lab, _ = ndimage.label(~occ)
    if occ[cy, cx]:
        raise SystemExit('le point de depart est dans un obstacle')
    libre = lab == lab[cy, cx]

    img = np.full((H, W), 205, dtype=np.uint8)   # inconnu
    img[libre] = 254
    img[occ] = 0
    img = img[::-1]                                # PGM : ligne 0 = y maximal

    os.makedirs(os.path.dirname(os.path.abspath(a.sortie)), exist_ok=True)
    with open(a.sortie + '.pgm', 'wb') as f:
        f.write(f'P5\n# carte de reference generee depuis {os.path.basename(a.monde)}\n{W} {H}\n255\n'.encode())
        f.write(img.tobytes())
    with open(a.sortie + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(a.sortie)}.pgm\nmode: trinary\nresolution: {r}\n'
                f'origin: [{x0:.3f}, {y0:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    noms = sorted(set(o[3] for o in obj))
    print(f'{len(obj)} geometries de {len(noms)} modeles ({", ".join(noms[:12])}{" ..." if len(noms) > 12 else ""}) ; carte {W} x {H} a {r} m, '
          f'origine ({x0:.3f}, {y0:.3f}) -> {a.sortie}.yaml')


if __name__ == '__main__':
    main()
