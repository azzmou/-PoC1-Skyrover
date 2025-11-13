#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu, BatteryState


class DroneInfoListener(Node):
    def __init__(self):
        super().__init__('drone_info_listener')

        # QoS compatibile con MAVROS (BestEffort, pochi messaggi in coda)
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Sottoscrizioni
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',  # ✅ topic corretto per PoseStamped
            self.pose_callback,
            qos_profile
        )

        self.imu_sub = self.create_subscription(
            Imu,
            '/mavros/imu/data',
            self.imu_callback,
            qos_profile
        )

        self.battery_sub = self.create_subscription(
            BatteryState,
            '/mavros/battery',
            self.battery_callback,
            qos_profile
        )

        self.get_logger().info(
            "✅ Subscribed to topics with BestEffort QoS:\n"
            "   • /mavros/local_position/pose\n"
            "   • /mavros/imu/data\n"
            "   • /mavros/battery"
        )

    def pose_callback(self, msg: PoseStamped):
        """Callback per la posizione del drone"""
        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z
        self.get_logger().info(f"[POSE] x={x:.2f}, y={y:.2f}, z={z:.2f}")

    def imu_callback(self, msg: Imu):
        """Callback per dati IMU"""
        ax = msg.linear_acceleration.x
        gy = msg.angular_velocity.y
        self.get_logger().info(f"[IMU] AccelX={ax:.2f}, GyroY={gy:.2f}")

    def battery_callback(self, msg: BatteryState):
        """Callback per stato batteria"""
        percent_str = "n/d"
        if msg.percentage is not None and not math.isnan(msg.percentage):
            percent_str = f"{msg.percentage * 100.0:.1f}%"

        volt_str = "n/d"
        if msg.voltage is not None and not math.isnan(msg.voltage):
            volt_str = f"{msg.voltage:.2f} V"

        self.get_logger().info(f"[BATTERY] {percent_str} | {volt_str}")


def main(args=None):
    rclpy.init(args=args)
    node = DroneInfoListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
