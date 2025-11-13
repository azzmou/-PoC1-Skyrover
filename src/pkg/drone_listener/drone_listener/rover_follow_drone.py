#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry

# --- utility ---
def yaw_from_quat(q):
    # evita tf_transformations / numpy vecchi
    # yaw = atan2(2(wz + xy), 1 - 2(y^2 + z^2))
    return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

def clamp(v, lo, hi): return max(lo, min(hi, v))
def ang_wrap(a):
    while a >  math.pi: a -= 2.0*math.pi
    while a < -math.pi: a += 2.0*math.pi
    return a

class RoverFollowDrone(Node):
    def __init__(self):
        super().__init__('rover_follow_drone')

        # ---- Parametri principali ----
        self.declare_parameter('drone_pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('odom_topic', '/odometry/filtered')     # se vuoto, proverà TF
        self.declare_parameter('world_frame', 'rover/map')
        self.declare_parameter('base_frame',  'base_link')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        # comportamento di inseguimento
        self.declare_parameter('leash', 2.0)              # m dietro il drone
        self.declare_parameter('side_offset', 0.0)        # m a sinistra (+) o destra (-) rispetto al drone
        self.declare_parameter('ema_alpha', 0.3)          # smoothing 0..1 (più alto = più reattivo)
        self.declare_parameter('max_lin', 0.8)            # m/s
        self.declare_parameter('max_ang', 1.5)            # rad/s
        self.declare_parameter('k_v', 0.8)                # guadagno velocità lineare
        self.declare_parameter('k_w', 1.8)                # guadagno velocità angolare
        self.declare_parameter('slowdown_radius', 1.0)    # entro questa distanza, riduci v
        self.declare_parameter('stop_radius', 0.15)       # sotto questa distanza, ferma v

        # robustezza / filtri
        self.declare_parameter('anti_teleport', 6.0)      # rifiuta salti > N metri tra campioni
        self.declare_parameter('max_age', 1.0)            # scarta target se troppo vecchio (s)
        self.declare_parameter('rate_hz', 20.0)           # frequenza comando

        # --- leggi param ---
        gp = self.get_parameter
        self.drone_topic   = gp('drone_pose_topic').value
        self.odom_topic    = gp('odom_topic').value
        self.world_frame   = gp('world_frame').value
        self.base_frame    = gp('base_frame').value
        self.cmd_vel_topic = gp('cmd_vel_topic').value

        self.leash         = float(gp('leash').value)
        self.side_offset   = float(gp('side_offset').value)
        self.ema_alpha     = float(gp('ema_alpha').value)
        self.max_lin       = float(gp('max_lin').value)
        self.max_ang       = float(gp('max_ang').value)
        self.k_v           = float(gp('k_v').value)
        self.k_w           = float(gp('k_w').value)
        self.slowdown_r    = float(gp('slowdown_radius').value)
        self.stop_r        = float(gp('stop_radius').value)
        self.anti_teleport = float(gp('anti_teleport').value)
        self.max_age       = float(gp('max_age').value)
        self.rate_hz       = float(gp('rate_hz').value)

        # stato
        self.drone_last = None    # (x,y,yaw, t)
        self.drone_ema  = None    # (x,y,yaw)
        self.rover_pose = None    # (x,y,yaw, t)

        # pub / sub
        self.pub_cmd = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.create_subscription(PoseStamped, self.drone_topic, self.on_drone_pose, qos_profile_sensor_data)

        if self.odom_topic:
            self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
            self.get_logger().info(f"📥 Rover pose da Odom: {self.odom_topic}")
        else:
            # TF fallback (non implemento trasformazioni complesse per evitare dipendenze)
            self.get_logger().warn("Nessun odom_topic. Aggiungi TF lookup se serve, o imposta odom_topic.")
        
        # loop controllo
        period = 1.0 / max(1.0, self.rate_hz)
        self.timer = self.create_timer(period, self.control_step)

        self.get_logger().info(
            "🤝 Rover follow Drone (direct /cmd_vel)\n"
            f"  drone: {self.drone_topic}\n"
            f"  rover: odom='{self.odom_topic or 'TF ' + self.world_frame+'→'+self.base_frame}'  frame={self.world_frame}\n"
            f"  leash={self.leash} side_offset={self.side_offset} | ema={self.ema_alpha}\n"
            f"  v<= {self.max_lin} m/s, w<= {self.max_ang} rad/s | k_v={self.k_v}, k_w={self.k_w}"
        )

    # --- callbacks ---
    def on_drone_pose(self, msg: PoseStamped):
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        yaw = yaw_from_quat(msg.pose.orientation)
        t = time.time()

        if self.drone_last is not None:
            dx = x - self.drone_last[0]
            dy = y - self.drone_last[1]
            jump = math.hypot(dx, dy)
            if jump > self.anti_teleport:
                self.get_logger().warn(f"Rifiuto salto drone {jump:.1f} m")
                return

        self.drone_last = (x, y, yaw, t)

        if self.drone_ema is None:
            self.drone_ema = (x, y, yaw)
        else:
            a = self.ema_alpha
            ex, ey, eyaw = self.drone_ema
            # filtro separato su yaw con wrap
            new_yaw = ang_wrap(eyaw + a * ang_wrap(yaw - eyaw))
            self.drone_ema = (ex + a*(x-ex), ey + a*(y-ey), new_yaw)

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.rover_pose = (float(p.x), float(p.y), yaw_from_quat(q), time.time())

    # --- controllo principale ---
    def control_step(self):
        now = time.time()
        if (self.drone_last is None) or (self.rover_pose is None):
            return

        # scarta target vecchio
        if (now - self.drone_last[3]) > self.max_age:
            self._stop("target scaduto")
            return

        # posizione target (dietro al drone di 'leash', con offset laterale)
        dx = math.cos(self.drone_ema[2])
        dy = math.sin(self.drone_ema[2])
        tx = self.drone_ema[0] - self.leash * dx - self.side_offset * dy
        ty = self.drone_ema[1] - self.leash * dy + self.side_offset * dx

        rx, ry, ryaw, _ = self.rover_pose

        # errore in frame rover: ruota il vettore world->base
        ex_w = tx - rx
        ey_w = ty - ry
        # ruota di -ryaw
        c = math.cos(-ryaw); s = math.sin(-ryaw)
        ex = c*ex_w - s*ey_w     # avanti (+)
        ey = s*ex_w + c*ey_w     # sinistra (+)

        dist = math.hypot(ex, ey)
        heading_to_target = math.atan2(ey, ex)  # in frame base_link

        # profilo velocità: slowdown vicino al target
        if dist < self.stop_r:
            v = 0.0
        else:
            v = self.k_v * dist
            if dist < self.slowdown_r:
                v *= (dist / self.slowdown_r)   # rampa morbida
            v = clamp(v, 0.0, self.max_lin)

        w = clamp(self.k_w * heading_to_target, -self.max_ang, self.max_ang)

        # pubblica
        twist = Twist()
        twist.linear.x  = v
        twist.angular.z = w
        self.pub_cmd.publish(twist)

    def _stop(self, why=""):
        twist = Twist()
        self.pub_cmd.publish(twist)
        if why:
            self.get_logger().debug(f"Stop: {why}")

def main(args=None):
    rclpy.init(args=args)
    node = RoverFollowDrone()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop("shutdown")
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
