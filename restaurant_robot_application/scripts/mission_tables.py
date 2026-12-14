#!/usr/bin/env python3
"""
Mission de service du robot serveur REV-B : visite des tables puis retour a la station de depart.

A lancer avec la simulation et Nav2 sur carte (voir launch/mission.launch.py) :
    ros2 launch restaurant_robot_application mission.launch.py
ou, la navigation tournant deja (simulation.launch.py nav:=true slam:=false) :
    ros2 run restaurant_robot_application mission_tables.py --ros-args -p ordre:="['table_3_cylindre','table_1_boite_nord_est']"

Parametres :
  points       fichier YAML des points (station_depart + livraisons) ; defaut :
               restaurant_robot_gazebo/config/points_<monde>.yaml
  monde        validation | restaurant (choisit le fichier par defaut)
  ordre        liste des tables a servir, dans l'ordre ; vide = ordre du fichier
  pause        arret a chaque table, s (temps simule)
  tentatives   nombre d'essais par but (2 = 1 nouvelle tentative), puis table ignoree
  timeout_but  duree max d'un but, s (temps simule) ; au-dela le but est annule (echec)
  csv          fichier de resultats ; defaut ~/ros2_ws/resultats/mission_<date>.csv

Mesures (par but) : succes/echec, duree, distance parcourue, erreur de position et d'orientation
finales. Distance et erreurs sont mesurees sur la VERITE TERRAIN Gazebo (/ground_truth/odom,
repere du monde = repere map de la carte), pas sur l'estimee AMCL. Critere T03 : erreur < 10 cm.
"""
import csv
import math
import os
import time
from datetime import datetime

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry

CRITERE_T03 = 0.10   # m


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionTables(Node):
    def __init__(self):
        super().__init__('mission_tables', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('monde', 'validation')
        self.declare_parameter('points', '')
        self.declare_parameter('ordre', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('pause', 3.0)
        self.declare_parameter('tentatives', 2)
        self.declare_parameter('timeout_but', 180.0)
        self.declare_parameter('csv', '')

        self.gt = None          # derniere pose reelle (geometry_msgs/Pose)
        self.distance = 0.0     # distance reelle cumulee depuis le debut du but courant
        self._prec = None
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 20)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.resultats = []

    # ---------- entrees ----------
    def _on_gt(self, msg):
        p = msg.pose.pose.position
        if self._prec is not None:
            self.distance += math.hypot(p.x - self._prec[0], p.y - self._prec[1])
        self._prec = (p.x, p.y)
        self.gt = msg.pose.pose

    def charger_points(self):
        chemin = self.get_parameter('points').value
        if not chemin:
            monde = self.get_parameter('monde').value
            chemin = os.path.join(get_package_share_directory('restaurant_robot_gazebo'), 'config',
                                  f'points_{monde}.yaml')
        with open(chemin) as f:
            pts = yaml.safe_load(f)
        base, tables = pts['station_depart'], pts['livraisons']
        try:
            ordre = [t.strip() for t in (self.get_parameter('ordre').value or []) if t.strip()]
        except rclpy.exceptions.ParameterUninitializedException:
            ordre = []         # parametre non fourni (ros2 run sans -p ordre:=...)
        ordre = ordre or list(tables)
        inconnues = [t for t in ordre if t not in tables]
        if inconnues:
            raise ValueError(f'tables inconnues dans "ordre" : {inconnues} ; disponibles : {list(tables)}')
        self.get_logger().info(f'Points : {chemin}')
        return base, [(t, tables[t]) for t in ordre]

    # ---------- attente de la navigation ----------
    def attendre_nav2(self):
        self.get_logger().info('Attente de Nav2 (bt_navigator actif) et de la verite terrain...')
        cli = self.create_client(GetState, '/bt_navigator/get_state')
        while rclpy.ok():
            if cli.wait_for_service(timeout_sec=1.0):
                f = cli.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, f, timeout_sec=2.0)
                if f.result() is not None and f.result().current_state.label == 'active':
                    break
            time.sleep(1.0)
        self.nav.wait_for_server()
        while rclpy.ok() and (self.gt is None or self.get_clock().now().nanoseconds == 0):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.attendre(2.0)   # premieres mises a jour des costmaps

    def attendre(self, secondes):
        """Attente en temps simule (la VM peut tourner moins vite que le temps reel)."""
        fin = self.get_clock().now() + Duration(seconds=secondes)
        while rclpy.ok() and self.get_clock().now() < fin:
            rclpy.spin_once(self, timeout_sec=0.05)

    def vider_costmaps(self):
        """Avant une nouvelle tentative : efface les obstacles memorises (ex. obstacle deplace)."""
        for srv in ('/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap'):
            cli = self.create_client(ClearEntireCostmap, srv)
            if cli.wait_for_service(timeout_sec=2.0):
                rclpy.spin_until_future_complete(self, cli.call_async(ClearEntireCostmap.Request()), timeout_sec=2.0)
            self.destroy_client(cli)

    # ---------- un but ----------
    def naviguer(self, x, y, yaw):
        """Un NavigateToPose ; renvoie (succes, message)."""
        but = NavigateToPose.Goal()
        but.pose.header.frame_id = 'map'
        but.pose.header.stamp = self.get_clock().now().to_msg()
        but.pose.pose.position.x, but.pose.pose.position.y = float(x), float(y)
        but.pose.pose.orientation.z, but.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        f = self.nav.send_goal_async(but)
        rclpy.spin_until_future_complete(self, f)
        poignee = f.result()
        if poignee is None or not poignee.accepted:
            return False, 'but refuse'
        r = poignee.get_result_async()
        limite = self.get_clock().now() + Duration(seconds=self.get_parameter('timeout_but').value)
        while rclpy.ok() and not r.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.get_clock().now() > limite:
                c = poignee.cancel_goal_async()
                rclpy.spin_until_future_complete(self, c, timeout_sec=5.0)
                return False, 'timeout'
        if not r.done():
            return False, 'interrompu'
        statut = r.result().status
        if statut == GoalStatus.STATUS_SUCCEEDED:
            return True, ''
        res = r.result().result
        code = getattr(res, 'error_code', 0)
        msg = getattr(res, 'error_msg', '')
        return False, {GoalStatus.STATUS_ABORTED: 'abandon', GoalStatus.STATUS_CANCELED: 'annule'}.get(
            statut, f'statut {statut}') + (f' (code {code}{" : " + msg if msg else ""})' if code else '')

    def servir(self, nom, pt, pause):
        """But avec nouvelles tentatives ; mesure sur la verite terrain ; enregistre une ligne."""
        x, y, yaw = pt['x'], pt['y'], pt.get('yaw', 0.0)
        n_max = max(1, int(self.get_parameter('tentatives').value))
        t0 = self.get_clock().now()
        self.distance = 0.0
        ok, motif, essai = False, '', 0
        for essai in range(1, n_max + 1):
            self.get_logger().info(f'-> {nom} ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):.0f} deg), essai {essai}/{n_max}')
            ok, motif = self.naviguer(x, y, yaw)
            if ok:
                break
            self.get_logger().warn(f'   echec de {nom} : {motif}')
            if essai < n_max:
                self.vider_costmaps()
                self.attendre(1.0)
        duree = (self.get_clock().now() - t0).nanoseconds / 1e9
        self.attendre(0.5)    # robot arrete : pose reelle stabilisee
        p = self.gt
        err_pos = math.hypot(p.position.x - x, p.position.y - y)
        err_yaw = abs(math.degrees(wrap(yaw_of(p.orientation) - yaw)))
        ligne = {'but': nom, 'resultat': 'succes' if ok else 'echec', 'tentatives': essai,
                 'duree_s': round(duree, 1), 'distance_m': round(self.distance, 2),
                 'erreur_position_cm': round(err_pos * 100, 1), 'erreur_orientation_deg': round(err_yaw, 1),
                 'T03_10cm': ('OK' if err_pos < CRITERE_T03 else 'HORS') if ok else '-',
                 'x_reel': round(p.position.x, 3), 'y_reel': round(p.position.y, 3), 'motif_echec': motif}
        self.resultats.append(ligne)
        if ok:
            self.get_logger().info(f'   {nom} atteint en {duree:.1f} s, {self.distance:.2f} m ; erreur reelle '
                                   f'{err_pos * 100:.1f} cm / {err_yaw:.1f} deg')
            if pause > 0:
                self.get_logger().info(f'   arret {pause:.0f} s (service)')
                self.attendre(pause)
        else:
            self.get_logger().error(f'   {nom} ignore apres {essai} essai(s) : {motif}')
        return ok

    # ---------- mission ----------
    def executer(self):
        base, tables = self.charger_points()
        pause = float(self.get_parameter('pause').value)
        self.attendre_nav2()
        self.get_logger().info(f'Mission : {len(tables)} table(s) : {", ".join(t for t, _ in tables)}')
        t0 = self.get_clock().now()
        for nom, pt in tables:
            self.servir(nom, pt, pause)
        self.servir('station_depart (retour)', base, 0.0)
        self.bilan((self.get_clock().now() - t0).nanoseconds / 1e9)

    def bilan(self, duree_totale):
        chemin = self.get_parameter('csv').value or os.path.expanduser(
            f'~/ros2_ws/resultats/mission_{datetime.now():%Y%m%d_%H%M%S}.csv')
        os.makedirs(os.path.dirname(chemin) or '.', exist_ok=True)
        with open(chemin, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(self.resultats[0]))
            w.writeheader()
            w.writerows(self.resultats)
        tete = f'{"but":<26} {"resultat":<8} {"essais":>6} {"duree s":>8} {"dist m":>7} {"err cm":>7} {"err deg":>8}  T03'
        lignes = [tete, '-' * len(tete)]
        for r in self.resultats:
            lignes.append(f'{r["but"]:<26} {r["resultat"]:<8} {r["tentatives"]:>6} {r["duree_s"]:>8.1f} '
                          f'{r["distance_m"]:>7.2f} {r["erreur_position_cm"]:>7.1f} {r["erreur_orientation_deg"]:>8.1f}  '
                          f'{r["T03_10cm"]}')
        n_ok = sum(r['resultat'] == 'succes' for r in self.resultats)
        lignes.append('-' * len(tete))
        lignes.append(f'{n_ok}/{len(self.resultats)} buts atteints ; duree totale {duree_totale:.1f} s (temps simule) ; '
                      f'distance totale {sum(r["distance_m"] for r in self.resultats):.2f} m')
        lignes.append(f'Resultats : {chemin}')
        print('\n=== BILAN DE LA MISSION ===\n' + '\n'.join(lignes), flush=True)


def main():
    rclpy.init()
    noeud = MissionTables()
    try:
        noeud.executer()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        noeud.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
