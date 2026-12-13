"""Genere xacro/inertias_cao.xacro a partir de mass_props.json (sortie de export_meshes.py)."""
import json, sys
d = json.load(open(sys.argv[1]))
L = d['links']
def f(v): return '0' if abs(v) < 1e-9 else f'{v:.6g}'
out = ['<?xml version="1.0"?>',
       '<!-- FICHIER GENERE AUTOMATIQUEMENT par tools/gen_inertias.py - ne pas editer a la main.',
       '     Source : STEP RS-000_Robot_Serveur_REV-B (geometrie CAO) + RS_Bilan_masse_stabilite_REV-B.json.',
       '     Pieces fabriquees : masse = volume CAO x masse volumique.',
       '     Pieces achetees (enveloppes) + forfait cablage 2,5 kg : masses ESTIMEES -> valeurs PROVISOIRES.',
       f"     Masse totale : {d['total']['mass']} kg ; CdG CAO (mm) : {d['total']['com_cad_mm']}",
       '     Unites SI ; CdG exprime dans le repere de chaque lien ; tenseur au CdG. -->',
       '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
for name, v in L.items():
    p = name.replace('_link', '')
    out.append(f'  <!-- {name} -->')
    out.append(f'  <xacro:property name="{p}_mass" value="{f(v["mass"])}"/>')
    for ax, val in zip('xyz', v['com_in_link']):
        out.append(f'  <xacro:property name="{p}_com_{ax}" value="{f(val)}"/>')
    for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'):
        out.append(f'  <xacro:property name="{p}_{k}" value="{f(v[k])}"/>')
    # macro d'insertion du bloc <inertial> (appelable par nom : <xacro:call macro="inertial_{p}"/>)
    out.append(f'  <xacro:macro name="inertial_{p}">')
    out.append(f'    <xacro:inertial_block m="${{{p}_mass}}" x="${{{p}_com_x}}" y="${{{p}_com_y}}" z="${{{p}_com_z}}"')
    out.append(f'      ixx="${{{p}_ixx}}" iyy="${{{p}_iyy}}" izz="${{{p}_izz}}" ixy="${{{p}_ixy}}" ixz="${{{p}_ixz}}" iyz="${{{p}_iyz}}"/>')
    out.append('  </xacro:macro>')
out.append('</robot>')
open(sys.argv[2], 'w').write('\n'.join(out) + '\n')
print('ok', len(L), 'liens')
