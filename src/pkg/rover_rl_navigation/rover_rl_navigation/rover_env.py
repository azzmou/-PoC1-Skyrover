import gymnasium as gym
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import time

class RoverEnv(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 10}

    def __init__(
        self,
        goal=(2.0, 2.0),
        max_steps=500,
        laser_clip=10.0,
        collision_threshold=0.2,
        goal_threshold=0.3,
        action_wait_sec=0.1,
    ):
        super().__init__()
        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('rover_rl_env')

        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 1)
        self.scan_sub = self.node.create_subscription(LaserScan, '/scan', self.scan_callback, 1)
        self.odom_sub = self.node.create_subscription(Odometry, '/odom/wheels', self.odom_callback, 1)

        # Parametri
        self.goal = np.array(goal, dtype=np.float32)
        self.max_steps = max_steps
        self.laser_clip = laser_clip
        self.collision_threshold = collision_threshold
        self.goal_threshold = goal_threshold
        self.action_wait_sec = action_wait_sec

        # Stato interno (inizializzati con valori dummy)
        self.laser_data = np.full(360, self.laser_clip, dtype=np.float32)
        self.position = np.array([0.0, 0.0], dtype=np.float32)  # saranno sovrascritti dai callback
        self.steps = 0
        self.last_dist = 0.0  # sarà calcolato in reset()

        # Spazi
        self.observation_space = gym.spaces.Box(
            low=-np.inf, high=np.inf, shape=(363,), dtype=np.float32
        )
        self.action_space = gym.spaces.Box(
            low=np.array([-0.5, -1.0]), high=np.array([0.5, 1.0]), dtype=np.float32
        )

        # Flag per dati aggiornati
        self.laser_received = False
        self.odom_received = False

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges, dtype=np.float32)
        if len(ranges) != 360:
            indices = np.linspace(0, len(ranges) - 1, 360).astype(int)
            ranges = ranges[indices]
        ranges = np.clip(ranges, 0.0, self.laser_clip)
        ranges[np.isnan(ranges)] = self.laser_clip
        ranges[np.isinf(ranges)] = self.laser_clip
        self.laser_data = ranges
        self.laser_received = True

    def odom_callback(self, msg):
        self.position[0] = msg.pose.pose.position.x
        self.position[1] = msg.pose.pose.position.y
        self.odom_received = True

    def _get_obs(self):
        rel_goal = self.goal - self.position
        dist_to_goal = np.linalg.norm(rel_goal)
        return np.concatenate([self.laser_data, rel_goal, [dist_to_goal]]).astype(np.float32)

    def _get_info(self):
        return {
            "distance": np.linalg.norm(self.goal - self.position),
            "collision": np.min(self.laser_data) < self.collision_threshold,
        }

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        # 🔸 NON resettare self.position manualmente!
        # Il rover rimane dove si trova nella simulazione.

        self.steps = 0
        self.laser_received = False
        self.odom_received = False

        # Attendi dati sensori aggiornati
        start = time.time()
        while not (self.laser_received and self.odom_received):
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if time.time() - start > 2.0:
                self.node.get_logger().warn("Timeout waiting for sensor data in reset!")
                break

        # Calcola la distanza reale dal goal
        self.last_dist = np.linalg.norm(self.goal - self.position)
        obs = self._get_obs()
        return obs, self._get_info()

    def step(self, action):
        twist = Twist()
        twist.linear.x = float(np.clip(action[0], -0.5, 0.5))
        twist.angular.z = float(np.clip(action[1], -1.0, 1.0))
        self.cmd_pub.publish(twist)

        # Attendi feedback
        self.laser_received = False
        self.odom_received = False
        start = time.time()
        while not (self.laser_received and self.odom_received):
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if time.time() - start > self.action_wait_sec:
                break

        self.steps += 1

        # Calcola reward
        current_dist = np.linalg.norm(self.goal - self.position)
        reward = 0.0
        reward += (self.last_dist - current_dist) * 50.0
        self.last_dist = current_dist

        if current_dist < self.goal_threshold:
            reward += 100.0

        if np.min(self.laser_data) < self.collision_threshold:
            reward -= 50.0

        reward -= 0.01  # penalità per tempo

        terminated = current_dist < self.goal_threshold or np.min(self.laser_data) < self.collision_threshold
        truncated = self.steps >= self.max_steps

        obs = self._get_obs()
        info = self._get_info()

        return obs, reward, terminated, truncated, info

    def close(self):
        if self.node:
            self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        super().close()