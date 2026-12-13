"""Export des maillages visuels (STL binaire, metres) par lien URDF + proprietes de masse par lien.
Source : STEP RS-000 REV-B (repere CAO = repere robot : origine sol, +X avant, +Z haut, mm).
Aucun fichier CAO n'est modifie. Usage : python3 export_meshes.py <step> <bilan.json> <meshes_dir> <out.json>"""
import sys, json, struct, os
import numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label, TDF_ChildIterator
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.BRep import BRep_Tool
from OCP.TopoDS import TopoDS

STEP, BILAN, MESHDIR, OUT = sys.argv[1:5]
os.makedirs(MESHDIR, exist_ok=True)

# --- Reperes des liens dans le repere CAO (mm) -------------------------------
Z_AXE = 75.0          # axe des roues motrices (STEP)
Y_ROUE = 210.0        # demi-voie (STEP)
LINK_ORIGIN = {
    'base_link': (0, 0, Z_AXE),
    'left_suspension_link': (0, Y_ROUE, Z_AXE), 'right_suspension_link': (0, -Y_ROUE, Z_AXE),
    'left_wheel_link': (0, Y_ROUE, Z_AXE), 'right_wheel_link': (0, -Y_ROUE, Z_AXE),
}
# Roulettes RS-114 : repere au droit du pivot (x = +/-200, y = +/-150), a la hauteur du centre du galet
# (z = 25 mm = rayon du galet D50) -> la sphere de contact de rayon 25 mm touche le sol a z = 0.
X_ROUL, Y_ROUL, R_GALET = 200.0, 150.0, 25.0
for nx, sx in (('front', 1), ('rear', -1)):
    for ny, sy in (('left', 1), ('right', -1)):
        LINK_ORIGIN[f'caster_{nx}_{ny}_link'] = (sx * X_ROUL, sy * Y_ROUL, R_GALET)
# --- Couleurs (reprises de la macro RS_Build_REV_B) -> groupes visuels de base_link
COLORS = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'part_colors.json')))
def color_group(ref):
    if ref in ('RS-134', 'RS-219'): return 'led'
    if ref in ('RS-315', 'RS-121'): return 'rouge'
    c = COLORS.get(ref) or (0.97, 0.97, 0.97)
    if min(c) >= 0.9: return 'blanc'
    if max(c) <= 0.2: return 'noir'
    return 'gris'

def link_of(ref, c):
    """Affectation des pieces aux liens (decision : moto-reducteur solidaire de la roue suspendue)."""
    side = 'left' if c[1] > 0 else 'right'
    if ref == 'RS-113': return f'{side}_wheel_link'
    if ref == 'RS-112': return f'{side}_suspension_link'
    if ref == 'RS-114': return f"caster_{'front' if c[0] > 0 else 'rear'}_{side}_link"
    return 'base_link'

# --- Lecture STEP ------------------------------------------------------------
doc = TDocStd_Document(TCollection_ExtendedString("d"))
r = STEPCAFControl_Reader(); r.SetNameMode(True); r.ReadFile(STEP); r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    a = TDataStd_Name(); return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else '?'
occ = []
def walk(lab, loc):
    ref = TDF_Label(); proto = lab
    if st.IsReference_s(lab):
        st.GetReferredShape_s(lab, ref); loc = loc.Multiplied(st.GetLocation_s(lab)); proto = ref
    if st.IsAssembly_s(proto):
        it = TDF_ChildIterator(proto, False)
        while it.More(): walk(it.Value(), loc); it.Next()
    else:
        occ.append((name(proto)[:6], st.GetShape_s(proto).Moved(loc)))
it = TDF_ChildIterator(st.Label(), False)
while it.More():
    l = it.Value()
    if st.IsFree_s(l) and st.IsAssembly_s(l): walk(l, TopLoc_Location())
    it.Next()

def triangles(shape):
    BRepMesh_IncrementalMesh(shape, 0.4, False, 0.3, True)
    tris = []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()); loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            tr = loc.Transformation(); rev = f.Orientation() == TopAbs_REVERSED
            P = [tri.Node(i).Transformed(tr) for i in range(1, tri.NbNodes() + 1)]
            P = np.array([[p.X(), p.Y(), p.Z()] for p in P])
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                if rev: b, c = c, b
                tris.append(P[[a - 1, b - 1, c - 1]])
        ex.Next()
    return tris

def write_stl(path, tris):
    with open(path, 'wb') as f:
        f.write(b'RS REV-B mesh, metres, repere du lien'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for t in tris:
            n = np.cross(t[1] - t[0], t[2] - t[0]); ln = np.linalg.norm(n); n = n / ln if ln > 0 else n
            f.write(struct.pack('<12fH', *n, *t[0], *t[1], *t[2], 0))

# --- Proprietes de masse -----------------------------------------------------
rows = json.load(open(BILAN))['rows']
rho = {rw['ref']: rw['masse'] / (rw['vol_cm3'] * 1e3) for rw in rows if rw['vol_cm3'] > 0}
forfait = [rw for rw in rows if rw['typ'] == 'Forfait']
groups, mass_parts = {}, {}
for ref, shp in occ:
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shp, g)
    c = g.CentreOfMass(); c = np.array([c.X(), c.Y(), c.Z()]); M = g.MatrixOfInertia()
    I = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    link = link_of(ref, c)
    m = rho[ref] * g.Mass()                       # kg
    mass_parts.setdefault(link, []).append((m, c / 1e3, I * (m / g.Mass()) * 1e-6))
    key = (link, color_group(ref) if link == 'base_link' else 'unique')
    groups.setdefault(key, []).extend(triangles(shp))
for f in forfait:      # cablage / visserie : masse ponctuelle estimee
    mass_parts['base_link'].append((f['masse'], np.array([f['cx'], f['cy'], f['cz']]) / 1e3, np.zeros((3, 3))))

def combine(parts):
    m = sum(p[0] for p in parts); c = sum(p[0] * p[1] for p in parts) / m; I = np.zeros((3, 3))
    for mi, ci, Ii in parts:
        d = ci - c; I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, c, I

res = {'links': {}, 'meshes': {}}
for link, parts in mass_parts.items():
    m, c, I = combine(parts)
    o = np.array(LINK_ORIGIN[link]) / 1e3
    res['links'][link] = dict(mass=round(m, 4), com_in_link=[round(v, 5) for v in (c - o)],
                              com_cad_mm=[round(v, 1) for v in c * 1e3],
                              ixx=I[0, 0], iyy=I[1, 1], izz=I[2, 2], ixy=I[0, 1], ixz=I[0, 2], iyz=I[1, 2])
tot = combine([(v['mass'], np.array(v['com_cad_mm']) / 1e3, np.zeros((3, 3))) for v in res['links'].values()])
res['total'] = dict(mass=round(tot[0], 3), com_cad_mm=[round(v, 1) for v in tot[1] * 1e3])

for (link, grp), tris in groups.items():
    if link.startswith('caster_') and link != 'caster_front_left_link':
        continue          # les 4 roulettes sont identiques et orientees pareil : un seul maillage
    o = np.array(LINK_ORIGIN[link])
    tris_m = [(t - o) / 1e3 for t in tris]
    fn = 'caster.stl' if link.startswith('caster_') else f"{link.replace('_link', '')}{'' if grp == 'unique' else '_' + grp}.stl"
    write_stl(os.path.join(MESHDIR, fn), tris_m)
    res['meshes'][fn] = dict(link=link, group=grp, triangles=len(tris_m))
json.dump(res, open(OUT, 'w'), indent=1)
for k, v in res['links'].items():
    print(f"{k:22s} m={v['mass']:7.3f}  com_link={v['com_in_link']}  I=({v['ixx']:.4f},{v['iyy']:.4f},{v['izz']:.4f}) ixz={v['ixz']:.4f}")
print('TOTAL', res['total'])
for k, v in res['meshes'].items(): print(k, v['triangles'], 'tri', os.path.getsize(os.path.join(MESHDIR, k)) // 1024, 'kB')
