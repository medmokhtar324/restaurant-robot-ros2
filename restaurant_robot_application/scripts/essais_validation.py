#!/usr/bin/env python3
"""
Essais de validation de la phase 1 (simulation physique) du robot serveur REV-B.

A lancer pendant que la simulation tourne :
    ros2 launch restaurant_robot_bringup simulation.launch.py
puis, dans un autre terminal :
    ros2 run restaurant_robot_application essais_validation.py --test 2     # un essai
    ros2 run restaurant_robot_application essais_validation.py --test all   # essais 1 a 7

Essais :
  1  Chargement          : entite presente dans Gazebo, 4 articulations publiees
  2  Stabilite physique  : robot immobile 5 s, derive de pose, roulis/tangage, suspension
  3  Commande des roues  : consigne /cmd_vel -> vitesses des roues mesurees vs theoriques (v/r)
  4  Ligne droite        : 2 m a 0,3 m/s, ecart odometrie / verite terrain Gazebo
  5  Rotation sur place  : 1 tour a 0,5 rad/s, angle mesure, derive du centre,
                           ecart odometrie / reel en rotation (< 2 %)
  6  Marche arriere      : 1 m a -0,2 m/s
  7  Odometrie et TF     : frequence /odom, chaine odom -> base_footprint -> base_link -> roues

La "verite terrain" est lue sur /ground_truth/odom (systeme OdometryPublisher de Gazebo Harmonic,
relaye par ros_gz_bridge) : pose reelle de base_footprint dans le monde.
Les seuils d'acceptation sont des valeurs de premiere validation, a ajuster si besoin.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
import tf2_ros

# Geometrie CAO REV-B (doit rester coherente avec diff_drive_controllers.yaml)
WHEEL_RADIUS = 0.075
WHEEL_SEPARATION = 0.420
ENTITY = 'restaurant_robot'


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def roll_pitch_of(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Essais(Node):
    def __init__(self):
        # temps simule : les durees d'essai suivent l'horloge de Gazebo (/clock)
        super().__init__('essais_validation', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom = None
        self.odom_stamps = []
        self.joints = {}
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 50)
        self.gt = None
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.results = []

    # ---------- reception ----------
    def _on_odom(self, msg):
        self.odom = msg
        self.odom_stamps.append(time.monotonic())

    def _on_gt(self, msg):
        self.gt = msg

    def _on_js(self, msg):
        for i, n in enumerate(msg.name):
            self.joints[n] = (msg.position[i] if i < len(msg.position) else float('nan'),
                              msg.velocity[i] if i < len(msg.velocity) else float('nan'))

    # ---------- outils ----------
    def wait_clock(self):
        """Attend la premiere valeur de /clock (sinon le temps simule reste a 0)."""
        t0 = time.monotonic()
        while self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > 10.0:
                raise RuntimeError('pas de /clock : Gazebo est-il lance ?')

    def spin_for(self, seconds):
        """Fait tourner le noeud pendant `seconds` secondes de temps SIMULE."""
        start = self.get_clock().now()
        while rclpy.ok() and (self.get_clock().now() - start) < Duration(seconds=seconds):
            rclpy.spin_once(self, timeout_sec=0.02)

    def ground_truth(self):
        """Derniere pose reelle du robot (geometry_msgs/Pose) publiee par Gazebo."""
        t0 = time.monotonic()
        while self.gt is None and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.gt is None:
            raise RuntimeError('aucun message sur /ground_truth/odom : robot apparu ? pont ros_gz_bridge lance ?')
        rclpy.spin_once(self, timeout_sec=0.05)
        return self.gt.pose.pose

    def drive(self, v, w, seconds):
        """Publie (v, w) a 20 Hz pendant `seconds` s de temps simule, puis arrete le robot."""
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        start = self.get_clock().now()
        while rclpy.ok() and (self.get_clock().now() - start) < Duration(seconds=seconds):
            self.cmd_pub.publish(msg)
            self.spin_for(0.05)
        self.cmd_pub.publish(Twist())
        self.spin_for(1.5)   # temps d'arret (limites d'acceleration du controleur)

    def wait_odom(self):
        t0 = time.monotonic()
        while self.odom is None and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.odom is None:
            raise RuntimeError('aucun message sur /odom : diff_drive_controller actif ? (ros2 control list_controllers)')

    def report(self, test, name, value, unit, ok, seuil):
        self.results.append((test, name, value, unit, ok, seuil))
        etat = 'OK ' if ok else 'ECHEC'
        self.get_logger().info(f'[essai {test}] {etat} {name} = {value:.4f} {unit}  (critere : {seuil})')

    def pose2d_odom(self):
        p = self.odom.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    # ---------- essais ----------
    def essai_1(self):
        self.get_logger().info('Essai 1 : chargement du robot dans Gazebo')
        p = self.ground_truth()
        self.report(1, 'robot present dans Gazebo (z de la base)', p.position.z, 'm', True, 'entite trouvee')
        attendus = ['left_wheel_joint', 'right_wheel_joint', 'left_suspension_joint', 'right_suspension_joint']
        # Attente jusqu'a 5 s : la decouverte DDS du premier abonnement peut depasser 1 s
        t0 = time.monotonic()
        while any(j not in self.joints for j in attendus) and time.monotonic() - t0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        manquants = [j for j in attendus if j not in self.joints]
        self.report(1, 'articulations publiees sur /joint_states', float(len(attendus) - len(manquants)), '/4',
                    not manquants, 'les 4 presentes' + (f' ; manquent : {manquants}' if manquants else ''))

    def essai_2(self):
        self.get_logger().info('Essai 2 : stabilite physique, robot immobile pendant 5 s')
        self.cmd_pub.publish(Twist())
        self.spin_for(1.0)
        p0 = self.ground_truth()
        self.spin_for(5.0)
        p1 = self.ground_truth()
        drift = math.hypot(p1.position.x - p0.position.x, p1.position.y - p0.position.y)
        roll, pitch = roll_pitch_of(p1.orientation)
        self.report(2, 'derive horizontale', drift * 1000, 'mm', drift < 0.005, '< 5 mm')
        self.report(2, 'roulis', math.degrees(abs(roll)), 'deg', abs(math.degrees(roll)) < 1.0, '< 1 deg')
        self.report(2, 'tangage', math.degrees(abs(pitch)), 'deg', abs(math.degrees(pitch)) < 1.0, '< 1 deg')
        self.report(2, 'hauteur base_footprint', p1.position.z * 1000, 'mm', abs(p1.position.z) < 0.01, '|z| < 10 mm')
        for side in ('left', 'right'):
            q = self.joints.get(f'{side}_suspension_joint', (float('nan'), 0))[0]
            self.report(2, f'suspension {side}', q * 1000, 'mm', abs(q) < 0.008,
                        '|q| < 8 mm (roue en appui, ressort precontraint)')

    def essai_3(self):
        v = 0.3
        self.get_logger().info(f'Essai 3 : commande des roues, v = {v} m/s')
        msg = Twist(); msg.linear.x = v
        for _ in range(60):       # 3 s : regime etabli apres la rampe d'acceleration
            self.cmd_pub.publish(msg); self.spin_for(0.05)
        wl = self.joints.get('left_wheel_joint', (0, float('nan')))[1]
        wr = self.joints.get('right_wheel_joint', (0, float('nan')))[1]
        self.cmd_pub.publish(Twist()); self.spin_for(1.5)
        w_th = v / WHEEL_RADIUS
        for name, w in (('roue gauche', wl), ('roue droite', wr)):
            err = abs(w - w_th) / w_th * 100
            self.report(3, f'{name} vitesse', w, 'rad/s', err < 5.0, f'{w_th:.2f} rad/s +/- 5 %')

    def _ligne(self, test, v, dist):
        self.wait_odom()
        g0 = self.ground_truth(); o0 = self.pose2d_odom()
        self.drive(v, 0.0, dist / abs(v))
        g1 = self.ground_truth(); o1 = self.pose2d_odom()
        d_gt = math.hypot(g1.position.x - g0.position.x, g1.position.y - g0.position.y)
        d_od = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
        lat = abs(wrap(yaw_of(g1.orientation) - yaw_of(g0.orientation)))
        self.report(test, 'distance reelle (Gazebo)', d_gt, 'm', abs(d_gt - dist) / dist < 0.10, f'{dist} m +/- 10 %')
        self.report(test, 'ecart odometrie / reel', abs(d_od - d_gt) * 1000, 'mm', abs(d_od - d_gt) < 0.03 * dist,
                    f'< {30 * dist:.0f} mm (3 %)')
        self.report(test, 'deviation de cap', math.degrees(lat), 'deg', math.degrees(lat) < 2.0, '< 2 deg')

    def essai_4(self):
        self.get_logger().info('Essai 4 : ligne droite, 2 m a 0,3 m/s')
        self._ligne(4, 0.3, 2.0)

    def essai_6(self):
        self.get_logger().info('Essai 6 : marche arriere, 1 m a -0,2 m/s')
        self._ligne(6, -0.2, 1.0)

    def essai_5(self):
        w = 0.5
        self.get_logger().info(f'Essai 5 : rotation sur place, 1 tour a {w} rad/s')
        self.wait_odom()
        g0 = self.ground_truth()
        yaw_prev = yaw_of(g0.orientation); total = 0.0
        yaw_od_prev = self.pose2d_odom()[2]; total_od = 0.0
        msg = Twist(); msg.angular.z = w
        start = self.get_clock().now()
        while (self.get_clock().now() - start) < Duration(seconds=2 * math.pi / w):
            self.cmd_pub.publish(msg); self.spin_for(0.05)
            y = yaw_of(self.ground_truth().orientation); total += wrap(y - yaw_prev); yaw_prev = y
            y = self.pose2d_odom()[2]; total_od += wrap(y - yaw_od_prev); yaw_od_prev = y
        self.cmd_pub.publish(Twist()); self.spin_for(1.5)
        g1 = self.ground_truth()
        total += wrap(yaw_of(g1.orientation) - yaw_prev)
        total_od += wrap(self.pose2d_odom()[2] - yaw_od_prev)
        shift = math.hypot(g1.position.x - g0.position.x, g1.position.y - g0.position.y)
        self.report(5, 'angle parcouru (Gazebo)', math.degrees(total), 'deg', abs(math.degrees(total) - 360) < 36,
                    '360 deg +/- 10 % (boucle ouverte, rampes incluses)')
        # Critere strict sur l'odometrie : detecte une voie effective differente de wheel_separation
        # (ex. contact roue/sol sur les aretes d'une collision cylindrique : ~9 % d'erreur).
        err_od = abs(total_od - total) / abs(total) * 100 if total else float('inf')
        self.report(5, 'ecart odometrie / reel (rotation)', err_od, '%', err_od < 2.0, '< 2 %')
        self.report(5, 'deplacement du centre', shift * 1000, 'mm', shift < 0.05, '< 50 mm')

    def essai_7(self):
        self.get_logger().info('Essai 7 : odometrie et TF')
        self.odom_stamps.clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.02)
        rate = len(self.odom_stamps) / 3.0
        rtf_note = '(frequence en temps reel : divisee par le facteur temps reel de Gazebo)'
        self.report(7, 'frequence /odom', rate, 'Hz', rate > 20.0, f'> 20 Hz {rtf_note}')
        self.wait_odom()
        ok_frames = self.odom.header.frame_id == 'odom' and self.odom.child_frame_id == 'base_footprint'
        self.report(7, 'reperes de /odom corrects (odom -> base_footprint)', 1.0 if ok_frames else 0.0, '',
                    ok_frames, f'lu : {self.odom.header.frame_id} -> {self.odom.child_frame_id}')
        for parent, child, z_exp in (('odom', 'base_footprint', None),
                                     ('base_footprint', 'base_link', 0.075),
                                     ('base_link', 'left_wheel_link', None),
                                     ('base_link', 'right_wheel_link', None),
                                     ('base_link', 'lidar_link', None)):
            try:
                tf = self.tf_buffer.lookup_transform(parent, child, Time(), timeout=Duration(seconds=2.0))
                z = tf.transform.translation.z
                ok = True if z_exp is None else abs(z - z_exp) < 1e-3
                self.report(7, f'TF {parent} -> {child} (z)', z, 'm', ok,
                            'disponible' + ('' if z_exp is None else f', z = {z_exp} m'))
            except Exception as e:  # noqa: BLE001
                self.report(7, f'TF {parent} -> {child}', float('nan'), '', False, f'introuvable : {e}')


def main():
    ap = argparse.ArgumentParser(description='Essais de validation phase 1 du robot serveur REV-B')
    ap.add_argument('--test', default='all', help='1 a 7 ou all')
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = Essais()
    tests = ['1', '2', '3', '4', '5', '6', '7'] if args.test == 'all' else [args.test]
    try:
        node.wait_clock()
        node.spin_for(0.5)
        for t in tests:
            getattr(node, f'essai_{t}')()
    except (RuntimeError, AttributeError) as e:
        node.get_logger().error(str(e))
    finally:
        node.cmd_pub.publish(Twist())
        n_ok = sum(1 for r in node.results if r[4])
        print(f'\n===== BILAN : {n_ok}/{len(node.results)} criteres respectes =====')
        for t, name, val, unit, ok, seuil in node.results:
            print(f"  essai {t} {'OK   ' if ok else 'ECHEC'} {name} = {val:.4f} {unit}  [{seuil}]")
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if node.results and all(r[4] for r in node.results) else 1)


if __name__ == '__main__':
    main()
