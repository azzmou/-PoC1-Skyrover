#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Quaternion

def yaw_from_quat(q: Quaternion) -> float:
    return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

def quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion(); h = 0.5 * yaw
    q.x = 0.0; q.y = 0.0; q.z = math.sin(h); q.w = math.cos(h)
    return q

class DroneToRoverGoal(Node):
    def __init__(self) -> None:
        super().__init__('drone_to_rover_goal')

        # Parametri minimi e stabili
        self.declare_parameter('drone_pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('mirror_move_base_simple', True)
        self.declare_parameter('mbs_topic', '/move_base_simple/goal')
        self.declare_parameter('goal_frame', 'map')

        # Follow semplice
        self.declare_parameter('d_follow', 2.0)
        self.declare_parameter('side_offset', 0.0)
        self.declare_parameter('copy_yaw', True)
        self.declare_parameter('yaw_fixed_deg', 0.0)

        # Rate & smoothing
        self.declare_parameter('min_xy_move', 0.4)
        self.declare_parameter('cooldown_sec', 0.8)
        self.declare_parameter('ema_alpha', 0.0)  # 0 = disattivo

        # *** NEW: shift globale per allineare la mappa ***
        self.declare_parameter('x_offset', 0.0)
        self.declare_parameter('y_offset', 0.0)
        # opzionale: zero al primo campione (comodo per riportare tutto vicino allo 0)
        self.declare_parameter('zero_at_first_pose', False)

        gp = self.get_parameter
        self.drone_pose_topic = gp('drone_pose_topic').value
        self.goal_topic       = gp('goal_topic').value
        self.mirror           = bool(gp('mirror_move_base_simple').value)
        self.mbs_topic        = gp('mbs_topic').value
        self.goal_frame       = gp('goal_frame').value
        self.d_follow         = float(gp('d_follow').value)
        self.side_offset      = float(gp('side_offset').value)
        self.copy_yaw         = bool(gp('copy_yaw').value)
        self.yaw_fixed_deg    = float(gp('yaw_fixed_deg').value)
        self.min_xy_move      = float(gp('min_xy_move').value)
        self.cooldown_sec     = float(gp('cooldown_sec').value)
        self.ema_alpha        = max(0.0, min(1.0, float(gp('ema_alpha').value)))
        self.x_offset         = float(gp('x_offset').value)
        self.y_offset         = float(gp('y_offset').value)
        self.zero_first       = bool(gp('zero_at_first_pose').value)

        # Stato
        self.last_pub_ns = 0
        self.last_pub_x  = None
        self.last_pub_y  = None
        self.smx = None; self.smy = None
        self.first_dx = None; self.first_dy = None  # per zero_at_first_pose

        # Pub/Sub
        self.pub_goal = self.create_publisher(PoseStamped, self.goal_topic, 10)
        self.pub_mbs  = self.create_publisher(PoseStamped, self.mbs_topic, 10) if self.mirror else None
        self.create_subscription(PoseStamped, self.drone_pose_topic, self.pose_cb, qos_profile_sensor_data)

        self.get_logger().info(
            "🎯 Baseline follower con offset\n"
            f"  in : {self.drone_pose_topic}\n"
            f"  out: {self.goal_topic} (mirror={self.mirror} → {self.mbs_topic})\n"
            f"  frame={self.goal_frame} | d_follow={self.d_follow} side_offset={self.side_offset}\n"
            f"  copy_yaw={self.copy_yaw} yaw_fixed={self.yaw_fixed_deg}° | min_move={self.min_xy_move}m cooldown={self.cooldown_sec}s\n"
            f"  ema_alpha={self.ema_alpha} | x_offset={self.x_offset} y_offset={self.y_offset} zero_at_first_pose={self.zero_first}"
        )

    def pose_cb(self, msg: PoseStamped) -> None:
        now_ns = self.get_clock().now().nanoseconds
        if (now_ns - self.last_pub_ns) < int(self.cooldown_sec * 1e9):
            return

        dx = float(msg.pose.position.x)
        dy = float(msg.pose.position.y)
        if self.zero_first and self.first_dx is None:
            self.first_dx, self.first_dy = dx, dy

        # Applica zero-at-first e offset globali
        if self.first_dx is not None:
            dx -= self.first_dx
            dy -= self.first_dy
        dx += self.x_offset
        dy += self.y_offset

        yaw = yaw_from_quat(msg.pose.orientation)
        tx = dx - self.d_follow * math.cos(yaw) - self.side_offset * math.sin(yaw)
        ty = dy - self.d_follow * math.sin(yaw) + self.side_offset * math.cos(yaw)

        # Smoothing opzionale
        if self.smx is None:
            self.smx, self.smy = tx, ty
        else:
            a = self.ema_alpha
            self.smx = a * tx + (1.0 - a) * self.smx
            self.smy = a * ty + (1.0 - a) * self.smy

        # Deadband
        if self.last_pub_x is not None:
            if math.hypot(self.smx - self.last_pub_x, self.smy - self.last_pub_y) < self.min_xy_move:
                return

        gyaw = yaw if self.copy_yaw else math.radians(self.yaw_fixed_deg)

        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = self.goal_frame
        goal.pose.position.x = self.smx
        goal.pose.position.y = self.smy
        goal.pose.position.z = 0.0
        goal.pose.orientation = quat_from_yaw(gyaw)

        self.pub_goal.publish(goal)
        if self.mirror and self.pub_mbs is not None:
            self.pub_mbs.publish(goal)

        self.last_pub_ns = now_ns
        self.last_pub_x  = self.smx
        self.last_pub_y  = self.smy
        self.get_logger().info(f"➡️ goal → ({self.smx:.2f}, {self.smy:.2f}) yaw={math.degrees(gyaw):.1f}° [{self.goal_frame}]")

def main(args=None):
    rclpy.init(args=args)
    node = DroneToRoverGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
