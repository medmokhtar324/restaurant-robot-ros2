#!/usr/bin/env python3
"""
Parcours automatique de cartographie des mondes "validation" (8 x 6 m) et "restaurant" (14 x 10 m).

A lancer avec la simulation et slam_toolbox (voir launch/slam.launch.py) :
    ros2 run restaurant_robot_navigation exploration_cartographie.py
    ros2 run restaurant_robot_navigation exploration_cartographie.py --ros-args -p monde:=restaurant
    ros2 run restaurant_robot_navigation exploration_cartographie.py --ros-args -p v_lin:=0.15 -p v_ang:=0.3 -p passages:=2

Le robot suit une liste de points de passage, donnes dans le repere du monde et convertis dans le repere
odom (origine = pose d'apparition, cap initial nul) :
rotation vers le point, ligne droite, puis un tour complet sur place aux points marques "tour"
(le LiDAR ne voit que +/-68 deg vers l'avant). Commande en boucle fermee sur /odom, publiee en
Twist sur /cmd_vel (relais -> diff_drive_controller). Vitesses moderees pour un bon recalage SLAM.
Aucun evitement d'obstacle : chaque parcours est trace a la main dans les zones libres du monde.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

# (x, y, tour complet sur place ?) dans le repere du monde ; robot 0.57 x 0.55 m
PARCOURS = {
    # boite (2.5, 1.8) 0.5x0.5, boite (-2.0, -1.9) 0.8x0.4, cylindre (-2.5, 1.8) r 0.25 ; murs x = +/-4.0, y = +/-3.0
    'validation': [
        (0.0, 0.0, True), (2.8, 0.0, True), (2.8, -1.9, True), (0.0, -1.9, False), (-0.8, -1.0, True),
        (-0.8, 1.9, False), (1.2, 1.9, True), (-0.8, 1.9, False), (-3.1, 0.0, True), (0.0, 0.0, True),
    ],
    # murs x = +/-7.0, y = +/-5.0 ; cuisine x < -4.5 (porte |y| < 0.75) ; tables 0.8x0.8 en x = -2, 0.75, 3.5 et
    # y = -3, 0, 3, chaises a +/-0.6 en y (rangees occupees jusqu'a |y - y_table| ~ 0.84). Allees parcourues :
    # x = -3.4 et 5.4 (verticales), y = +/-1.5 et +/-4.4 (horizontales). Le fond de la cuisine (couloir de
    # 2,5 x 10 m, recalage mal contraint avec un LiDAR a +/-68 deg) n'est pas parcouru : carte deformee ; seule
    # la zone station / porte, vue depuis la station et la porte, sert aux missions.
    'restaurant': [
        (-6.15, 0.0, True), (-3.4, 0.0, True), (-3.4, -1.5, False), (-0.6, -1.5, True), (2.1, -1.5, True), (5.4, -1.5, True),
        (5.4, -4.4, True), (2.1, -4.4, False), (-0.6, -4.4, True), (-3.4, -4.4, True), (-3.4, 1.5, False),
        (-0.6, 1.5, True), (2.1, 1.5, True), (5.4, 1.5, True), (5.4, 4.4, True), (2.1, 4.4, False),
        (-0.6, 4.4, True), (-3.4, 4.4, True), (-3.4, 0.0, False), (-6.15, 0.0, True),
    ],
}
ORIGINE = {'validation': (0.0, 0.0), 'restaurant': (-6.15, 0.0)}  # = poses_apparition.yaml (cap nul)
V_LIN = 0.25      # m/s
V_ANG = 0.5       # rad/s
TOL_POS = 0.08    # m
TOL_ANG = 0.05    # rad


def norm(a):
    return math.atan2(math.sin(a), math.cos(a))


class Exploration(Node):
    def __init__(self):
        super().__init__('exploration_cartographie', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pose = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        # Parametres : vitesses et nombre de passages sur le parcours (passages > 1 : plus de fermetures
        # de boucle pour slam_toolbox, le robot revenant sur des zones deja cartographiees)
        self.v_lin = self.declare_parameter('v_lin', V_LIN).value
        self.v_ang = self.declare_parameter('v_ang', V_ANG).value
        passages = int(self.declare_parameter('passages', 1).value)
        monde = self.declare_parameter('monde', 'validation').value
        parcours, (ox, oy) = PARCOURS[monde], ORIGINE[monde]
        self.etapes = []
        for _ in range(passages):
            for x, y, tour in parcours:
                self.etapes.append(('aller', x - ox, y - oy))
                if tour:
                    self.etapes.append(('tour', 0.0, 0.0))
        self.i = 0
        self.tour_cumul = None
        self.tour_dernier = None
        self.create_timer(0.05, self.boucle)
        self.get_logger().info(f'Parcours de cartographie {monde} : {len(parcours)} points x {passages} passage(s), '
                               f'{self.v_lin} m/s, {self.v_ang} rad/s')

    def on_odom(self, msg):
        p = msg.pose.pose
        yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        self.pose = (p.position.x, p.position.y, yaw)

    def cmd(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.pub.publish(t)

    def suivante(self):
        self.i += 1
        self.tour_cumul = None
        self.cmd()

    def boucle(self):
        if self.pose is None:
            return
        if self.i >= len(self.etapes):
            self.cmd()
            self.get_logger().info('Parcours termine : enregistrer la carte (map_saver_cli).')
            raise SystemExit
        x, y, yaw = self.pose
        kind, gx, gy = self.etapes[self.i]
        if kind == 'tour':
            if self.tour_cumul is None:
                self.tour_cumul, self.tour_dernier = 0.0, yaw
                self.get_logger().info(f'Tour sur place en ({x:.2f}, {y:.2f})')
            self.tour_cumul += abs(norm(yaw - self.tour_dernier))
            self.tour_dernier = yaw
            if self.tour_cumul >= 2.0 * math.pi:
                self.suivante()
            else:
                self.cmd(0.0, self.v_ang)
            return
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < TOL_POS:
            self.get_logger().info(f'Point ({gx:.2f}, {gy:.2f}) (odom) atteint')
            self.suivante()
            return
        err = norm(math.atan2(dy, dx) - yaw)
        if abs(err) > 0.3:          # d'abord s'orienter
            self.cmd(0.0, math.copysign(self.v_ang, err) if abs(err) > TOL_ANG else 0.0)
        else:                       # avancer en corrigeant le cap
            self.cmd(min(self.v_lin, 0.8 * dist), max(-self.v_ang, min(self.v_ang, 1.5 * err)))


def main():
    rclpy.init()
    node = Exploration()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        if rclpy.ok():
            node.cmd()  # arret du robot
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
