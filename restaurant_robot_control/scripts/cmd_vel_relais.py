#!/usr/bin/env python3
"""
Relais entre les sujets "standard" du robot et le diff_drive_controller de ROS 2 Jazzy.

  /cmd_vel (geometry_msgs/Twist)  ->  /diff_drive_controller/cmd_vel (geometry_msgs/TwistStamped)
  /diff_drive_controller/odom     ->  /odom (nav_msgs/Odometry)

Pourquoi : sous Jazzy, le diff_drive_controller n'accepte que des TwistStamped, alors que
teleop_twist_keyboard, Nav2 (velocity_smoother) et les scripts d'essais publient des Twist sur /cmd_vel.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry


class CmdVelRelais(Node):
    def __init__(self):
        super().__init__('cmd_vel_relais', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('frame_id', 'base_footprint')
        self.frame_id = self.get_parameter('frame_id').value
        self.pub_cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.pub_odom.publish, 10)

    def on_cmd(self, msg: Twist):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.twist = msg
        self.pub_cmd.publish(out)


def main():
    rclpy.init()
    node = CmdVelRelais()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C / arret du launch : le contexte est deja ferme, ne pas detruire le noeud a la main
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
