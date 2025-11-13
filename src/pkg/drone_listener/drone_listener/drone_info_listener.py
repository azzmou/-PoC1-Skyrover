#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu, BatteryState


class DroneInfoListener(Node):
    def __init__(self):
        super().__init__('drone_info_listener')

        # Parametri (sovrascrivibili con ros2 param)
        self.declare_parameter('pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('imu_topic', '/mavros/imu/data')
        self.declare_parameter('battery_topic', '/mavros/battery')

        pose_topic = self.get_parameter('pose_topic').get_parameter_value().string_value
        imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        battery_topic = self.get_parameter('battery_topic').get_parameter_value().string_value

        # QoS per stream sensori (BestEffort, coda corta), compatibile con MAVROS
        qos = qos_profile_sensor_data

        # Sottoscrizioni
        self.pose_sub = self.create_subscription(PoseStamped, pose_topic, self.pose_cb, qos)
        self.imu_sub = self.create_subscription(Imu, imu_topic, self.imu_cb, qos)
        self.batt_sub = self.create_subscription(BatteryState, battery_topic, self.battery_cb, qos)

        self.pose_cnt = 0
        self.imu_cnt = 0
        self.batt_cnt = 0

        # Heartbeat: così sai che il nodo è vivo anche se non arrivano messaggi
        self.create_timer(2.0, self.heartbeat)

        self.get_logger().info(
            "✅ Subscribed (sensor_data QoS):\n"
            f"   • pose: {pose_topic}\n"
            f"   • imu:  {imu_topic}\n"
            f"   • batt: {battery_topic}"
        )

    def heartbeat(self):
        self.get_logger().info(
            f"⏱️ alive | pose:{self.pose_cnt} imu:{self.imu_cnt} batt:{self.batt_cnt}"
        )

    def pose_cb(self, msg: PoseStamped):
        self.pose_cnt += 1
        x, y, z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        self.get_logger().info(f"[POSE] x={x:.2f}, y={y:.2f}, z={z:.2f}")

    def imu_cb(self, msg: Imu):
        self.imu_cnt += 1
        ax = msg.linear_acceleration.x
        gy = msg.angular_velocity.y
        self.get_logger().info(f"[IMU] AccelX={ax:.2f}, GyroY={gy:.2f}")

    def battery_cb(self, msg: BatteryState):
        self.batt_cnt += 1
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
