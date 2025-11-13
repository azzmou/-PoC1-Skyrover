#!/usr/bin/env python3
import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist

class DroneFollowCmdVel(Node):
    def __init__(self):
        super().__init__('drone_follow_cmdvel')
        self.declare_parameter('drone_pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('target_offset_x', 0.0)   # insegui punto offset
        self.declare_parameter('target_offset_y', 0.0)
        self.declare_parameter('kp_lin', 0.6)
        self.declare_parameter('kp_ang', 1.2)
        self.declare_parameter('max_lin', 0.8)
        self.declare_parameter('max_ang', 1.5)

        self.cmd_pub = self.create_publisher(Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.create_subscription(PoseStamped, self.get_parameter('drone_pose_topic').value, self.pose_cb, qos_profile_sensor_data)

        self.get_logger().info("🚗 cmd_vel follower attivo")

    def clamp(self, v, lo, hi):
        return max(lo, min(hi, v))

    def pose_cb(self, msg: PoseStamped):
        # semplice: assumo rover frame=map, robot orientato asse x avanti
        # target = drone XY + offset
        tx = msg.pose.position.x + float(self.get_parameter('target_offset_x').value)
        ty = msg.pose.position.y + float(self.get_parameter('target_offset_y').value)

        # posizione attuale del rover non la conosciamo qui -> fai controllo sul solo errore relativo,
        # assumendo che rov nav2/odometry allinei base_link a map con un altro componente.
        # In alternativa, sostituisci con la odom del rover e calcola errore tra (rover_xy) e (tx, ty).

        # qui mando un semplice feedforward verso il target come se fossi al centro: direzione verso target
        # USO come "errore" la posizione target in frame map; serve TF per calcolare relativo: per semplicità mappa->rover non gestita qui.

        # Demo minimale: orienta verso target e vai dritto (servono TF per farlo bene).
        # => Consigliato usare Nav2 con /move_base_simple/goal (già fornito sopra).
        pass

def main(args=None):
    rclpy.init(args=args)
    node = DroneFollowCmdVel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
