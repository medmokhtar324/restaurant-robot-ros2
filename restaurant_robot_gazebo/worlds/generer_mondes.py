"""Regenere validation.world et restaurant.world (SDF 1.9, Gazebo Harmonic) : python3 generer_mondes.py"""
import math, os
HERE = os.path.dirname(os.path.abspath(__file__))
HEAD = '''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{name}">
    <!-- {desc} -->
    <!-- Gazebo Harmonic (gz-sim 8) : moteur physique par defaut DART, pas de 1 ms -->
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <gravity>0 0 -9.81</gravity>
    <!-- Systemes indispensables de gz-sim -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <!-- Capteurs (LiDAR gpu_lidar du robot) : rendu ogre2 -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.80 0.85 1</background>
      <shadows>false</shadows>
    </scene>
    <!-- Lumiere et sol definis ici (pas de telechargement depuis Gazebo Fuel) -->
    <light type="directional" name="soleil">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="sol">
      <static>true</static>
      <link name="l">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.78 0.78 0.76 1</ambient><diffuse>0.78 0.78 0.76 1</diffuse></material></visual>
      </link>
    </model>
'''
TAIL = '''  </world>
</sdf>
'''
def wall(name, x, y, lx, ly, h=1.0, color='0.85 0.85 0.80 1'):
    return f'''    <model name="{name}"><static>true</static><pose>{x} {y} {h/2} 0 0 0</pose>
      <link name="l"><collision name="c"><geometry><box><size>{lx} {ly} {h}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{lx} {ly} {h}</size></box></geometry><material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual></link></model>
'''
def room(L, W, t=0.10, h=1.0, pre='mur'):
    return (wall(f'{pre}_nord', 0, W/2 + t/2, L + 2*t, t, h) + wall(f'{pre}_sud', 0, -W/2 - t/2, L + 2*t, t, h) +
            wall(f'{pre}_est', L/2 + t/2, 0, t, W, h) + wall(f'{pre}_ouest', -L/2 - t/2, 0, t, W, h))
def inc(uri, name, x, y, yaw=0.0):
    return f'    <include><uri>model://{uri}</uri><name>{name}</name><pose>{x} {y} 0 0 0 {yaw:.4f}</pose></include>\n'
def floor_mark(name, x, y, lx, ly, color):
    return f'''    <model name="{name}"><static>true</static><pose>{x} {y} 0.002 0 0 0</pose>
      <link name="l"><visual name="v"><geometry><box><size>{lx} {ly} 0.002</size></box></geometry><material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual></link></model>
'''

# ---------------- Monde 1 : validation mecanique ----------------
s = HEAD.format(name='validation', desc='Monde de VALIDATION mecanique : piece 8 x 6 m, 3 obstacles, une zone de circulation. Robot au centre (0, 0).')
s += room(8.0, 6.0)
s += '    <!-- Zone de circulation (marquage visuel, sans collision) : 6 x 1,2 m le long de X, pour les essais en ligne droite -->\n'
s += floor_mark('zone_circulation', 0.0, 0.0, 6.0, 1.2, '0.30 0.55 0.90 1')
s += '    <!-- Obstacles hors de la zone de circulation -->\n'
s += wall('obstacle_boite_1', 2.5, 1.8, 0.5, 0.5, 0.5, '0.80 0.40 0.10 1')
s += wall('obstacle_boite_2', -2.0, -1.9, 0.8, 0.4, 0.4, '0.80 0.40 0.10 1')
s += '''    <model name="obstacle_cylindre"><static>true</static><pose>-2.5 1.8 0.4 0 0 0</pose>
      <link name="l"><collision name="c"><geometry><cylinder><radius>0.25</radius><length>0.8</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.25</radius><length>0.8</length></cylinder></geometry><material><ambient>0.80 0.40 0.10 1</ambient><diffuse>0.80 0.40 0.10 1</diffuse></material></visual></link></model>
'''
open(os.path.join(HERE, 'validation.world'), 'w').write(s + TAIL)

# ---------------- Monde 2 : restaurant ----------------
s = HEAD.format(name='restaurant', desc='Monde RESTAURANT : salle 14 x 10 m, 9 tables x 2 chaises, allees >= 1,4 m, station de depart, 4 points de livraison. Voir config/points_restaurant.yaml.')
s += room(14.0, 10.0, h=1.2)
s += '    <!-- Cloison de cuisine avec passe de 1,5 m (y de -0,75 a 0,75) -->\n'
s += wall('cloison_cuisine_nord', -4.5, 2.875, 0.10, 4.25, 1.2)
s += wall('cloison_cuisine_sud', -4.5, -2.875, 0.10, 4.25, 1.2)
s += '    <!-- Station de depart contre le mur ouest (cote cuisine) -->\n'
s += inc('station_depart', 'station_depart', -6.70, 0.0, 0.0)
tables = [(x, y) for x in (-2.0, 0.75, 3.5) for y in (-3.0, 0.0, 3.0)]
s += '    <!-- 9 tables (pas 2,75 m en X, 3 m en Y) ; chaises de part et d\'autre en Y -->\n'
for i, (x, y) in enumerate(tables, 1):
    s += inc('table_carree', f'table_{i}', x, y)
    s += inc('chaise', f'chaise_{i}a', x, y + 0.60, -math.pi / 2)   # dossier vers l'exterieur
    s += inc('chaise', f'chaise_{i}b', x, y - 0.60, math.pi / 2)
s += '    <!-- Points de livraison : devant la face -X des tables 1, 5, 7 et 9 -->\n'
for k, t in enumerate((1, 5, 7, 9), 1):
    x, y = tables[t - 1]
    s += inc('cible_livraison', f'livraison_{k}_table_{t}', x - 0.85, y)
open(os.path.join(HERE, 'restaurant.world'), 'w').write(s + TAIL)
print('tables', tables)
