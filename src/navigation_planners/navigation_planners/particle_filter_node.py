#!/usr/bin/env python3
import math
import numpy as np
from scipy.ndimage import distance_transform_edt

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseArray, Pose, TransformStamped
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
import tf_transformations

class MonteCarloLocalizer(Node):
    def __init__(self):
        super().__init__('custom_mcl_node')

        # --- Parameters ---
        self.num_particles = 300
        self.sigma_hit = 0.2          # Lidar standard deviation (meters)
        self.z_hit = 0.8              # Weight for expected hit
        self.z_rand = 0.2             # Weight for random noise
        self.laser_step = 12          # Downsample: take every 12th lidar beam
        self.min_delta_dist = 0.03    # Motion gate: 3 cm
        self.min_delta_angle = 0.04   # Motion gate: ~2.3 degrees

        # Odometry noise parameters [d_rot1, d_trans, d_rot2]
        self.odom_noise = np.array([0.02, 0.02, 0.02])

        # --- State Variables ---
        self.map_data = None
        self.dist_map = None          # Pre-computed Likelihood Field (meters)
        self.map_info = None
        self.particles = None         # Shape: (N, 3) -> [x, y, theta]
        self.weights = np.ones(self.num_particles) / self.num_particles
        
        self.last_odom_pose = None
        self.is_initialized = False
        self.moved = True             # True if a correction is due (robot moved or was re-seeded)
        self.last_estimate = None     # Last (x, y, yaw) in the map frame
        self.laser_offset = None      # (x, y, yaw) of the laser in base_link, read once from TF

        # --- TF ---
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- QoS Setup ---
        map_qos = QoSProfile(
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            depth=1
        )

        # --- Subscriptions ---
        self.sub_map = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos
        )
        self.sub_init_pose = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.initial_pose_callback, 10
        )
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        # --- Publishers ---
        self.pub_particles = self.create_publisher(PoseArray, '/particlecloud', 10)

        self.get_logger().info("MCL Node initialized. Waiting for /map and /initialpose...")

    # =========================================================================
    # 1. Map & Likelihood Field Pre-computation
    # =========================================================================
    def map_callback(self, msg: OccupancyGrid):
        if self.map_data is not None:
            return  # Static map already built

        self.map_info = msg.info
        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution

        # Reshape occupancy grid (0: free, 100: occupied, -1: unknown)
        raw_grid = np.array(msg.data, dtype=np.int8).reshape((height, width))
        
        # Binary grid where obstacles = 0, free/unknown = 1
        obstacle_mask = np.where(raw_grid > 50, 0, 1)

        # Distance transform calculates euclidean distance in grid cells to nearest obstacle
        dist_grid = distance_transform_edt(obstacle_mask)
        self.dist_map = dist_grid * resolution  # Convert to meters
        self.map_data = raw_grid

        self.get_logger().info(f"Likelihood field created for map ({width}x{height})")

    # =========================================================================
    # 2. Particle Initialization (/initialpose from RViz)
    # =========================================================================
    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, yaw = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])

        # Distribute particles around the initial estimate (Gaussian distribution)
        self.particles = np.zeros((self.num_particles, 3))
        self.particles[:, 0] = np.random.normal(x, 0.25, self.num_particles)
        self.particles[:, 1] = np.random.normal(y, 0.25, self.num_particles)
        self.particles[:, 2] = np.random.normal(yaw, 0.15, self.num_particles)
        self.weights = np.ones(self.num_particles) / self.num_particles

        self.is_initialized = True
        self.moved = True
        self.publish_particles(msg.header.stamp)
        self.get_logger().info(f"Particles seeded around x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

    # =========================================================================
    # 3. Motion Model (Prediction via Odometry)
    # =========================================================================
    def odom_callback(self, msg: Odometry):
        if not self.is_initialized:
            return

        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _, _, yaw = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        current_odom = np.array([pos.x, pos.y, yaw])

        if self.last_odom_pose is None:
            self.last_odom_pose = current_odom
            return

        # Calculate odometry deltas in the robot's local reference frame
        dx = current_odom[0] - self.last_odom_pose[0]
        dy = current_odom[1] - self.last_odom_pose[1]
        dyaw = math.atan2(math.sin(current_odom[2] - self.last_odom_pose[2]),
                          math.cos(current_odom[2] - self.last_odom_pose[2]))

        dist_moved = math.hypot(dx, dy)
        if dist_moved < self.min_delta_dist and abs(dyaw) < self.min_delta_angle:
            return  # Motion gate: skip update if the robot is stationary

        # Decompose into rot1, trans, rot2
        drot1 = math.atan2(dy, dx) - self.last_odom_pose[2] if dist_moved > 0.001 else 0.0
        dtrans = dist_moved
        drot2 = dyaw - drot1

        # Apply noisy motion update to all particles
        n_p = self.num_particles
        noisy_rot1 = drot1 + np.random.normal(0, self.odom_noise[0], n_p)
        noisy_trans = dtrans + np.random.normal(0, self.odom_noise[1], n_p)
        noisy_rot2 = drot2 + np.random.normal(0, self.odom_noise[2], n_p)

        self.particles[:, 0] += noisy_trans * np.cos(self.particles[:, 2] + noisy_rot1)
        self.particles[:, 1] += noisy_trans * np.sin(self.particles[:, 2] + noisy_rot1)
        self.particles[:, 2] += noisy_rot1 + noisy_rot2
        self.particles[:, 2] = np.arctan2(np.sin(self.particles[:, 2]), np.cos(self.particles[:, 2]))

        self.last_odom_pose = current_odom
        self.moved = True

    # =========================================================================
    # 4. Sensor Model (Likelihood Field Correction) & Resampling
    # =========================================================================
    def get_laser_offset(self, laser_frame):
        """Mounting position of the laser in base_link. It is fixed, so look it up once."""
        if self.laser_offset is None:
            try:
                t = self.tf_buffer.lookup_transform('base_link', laser_frame, rclpy.time.Time())
            except TransformException as ex:
                self.get_logger().warn(
                    f'Waiting for transform base_link -> {laser_frame}: {ex}',
                    throttle_duration_sec=2.0)
                return None
            q = t.transform.rotation
            _, _, yaw = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
            self.laser_offset = (t.transform.translation.x, t.transform.translation.y, yaw)
            self.get_logger().info(
                f'Laser offset in base_link: x={self.laser_offset[0]:.3f}, '
                f'y={self.laser_offset[1]:.3f}, yaw={yaw:.3f}')
        return self.laser_offset

    def scan_callback(self, msg: LaserScan):
        if not self.is_initialized or self.dist_map is None or self.last_odom_pose is None:
            return

        # Without motion, another correction would only repeat the same evidence and
        # collapse the particles into copies of one. Keep the transform alive instead.
        if not self.moved and self.last_estimate is not None:
            self.publish_map_to_odom_transform(*self.last_estimate, msg.header.stamp)
            return

        laser_offset = self.get_laser_offset(msg.header.frame_id)
        if laser_offset is None:
            return
        laser_x, laser_y, laser_yaw = laser_offset

        ranges = np.array(msg.ranges)[::self.laser_step]
        angles = np.arange(len(msg.ranges))[::self.laser_step] * msg.angle_increment + msg.angle_min

        # Filter out NaN/Inf readings and out-of-range beams
        valid_idx = (ranges >= msg.range_min) & (ranges <= msg.range_max) & np.isfinite(ranges)
        ranges = ranges[valid_idx]
        angles = angles[valid_idx]

        if len(ranges) == 0:
            return

        self.moved = False

        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        res = self.map_info.resolution
        h, w = self.dist_map.shape

        # Vectorized likelihood scoring across all particles
        # shape: (N, 1) and (1, M)
        p_x = self.particles[:, 0:1]
        p_y = self.particles[:, 1:2]
        p_theta = self.particles[:, 2:3]

        # A particle is a base_link pose, so first move from there to the laser
        cos_t, sin_t = np.cos(p_theta), np.sin(p_theta)
        laser_px = p_x + cos_t * laser_x - sin_t * laser_y
        laser_py = p_y + sin_t * laser_x + cos_t * laser_y

        beam_angles = p_theta + laser_yaw + angles  # (N, M)
        hit_x = laser_px + ranges * np.cos(beam_angles)
        hit_y = laser_py + ranges * np.sin(beam_angles)

        # Convert continuous coordinates to discrete grid cell indices
        grid_u = np.floor((hit_x - origin_x) / res).astype(int)
        grid_v = np.floor((hit_y - origin_y) / res).astype(int)

        # Bounds check
        in_bounds = (grid_u >= 0) & (grid_u < w) & (grid_v >= 0) & (grid_v < h)
        grid_u = np.clip(grid_u, 0, w - 1)
        grid_v = np.clip(grid_v, 0, h - 1)

        # Retrieve distance to nearest obstacle
        distances = self.dist_map[grid_v, grid_u]
        # Assign maximum penalty distance if projected beam fell outside map bounds
        distances[~in_bounds] = 5.0

        # Gaussian likelihood model
        probs = self.z_hit * np.exp(-(distances ** 2) / (2 * (self.sigma_hit ** 2))) + self.z_rand
        log_weights = np.sum(np.log(probs), axis=1)

        # Normalize weights safely in log space
        log_weights -= np.max(log_weights)
        raw_weights = np.exp(log_weights)
        self.weights = raw_weights / np.sum(raw_weights)

        # --- Low-Variance Resampler ---
        self.low_variance_resample()

        # Compute estimated robot pose (weighted mean)
        est_x = np.sum(self.particles[:, 0] * self.weights)
        est_y = np.sum(self.particles[:, 1] * self.weights)
        est_yaw = math.atan2(
            np.sum(np.sin(self.particles[:, 2]) * self.weights),
            np.sum(np.cos(self.particles[:, 2]) * self.weights)
        )

        # Publish visualizations and the critical map -> odom transform
        stamp = msg.header.stamp
        self.last_estimate = (est_x, est_y, est_yaw)
        self.publish_particles(stamp)
        self.publish_map_to_odom_transform(est_x, est_y, est_yaw, stamp)

    def low_variance_resample(self):
        N = self.num_particles
        new_particles = np.zeros_like(self.particles)
        r = np.random.uniform(0, 1.0 / N)
        c = self.weights[0]
        i = 0

        for m in range(N):
            u = r + m * (1.0 / N)
            while u > c and i < N - 1:
                i += 1
                c += self.weights[i]
            new_particles[m] = self.particles[i]

        self.particles = new_particles
        self.weights = np.ones(N) / N

    # =========================================================================
    # 5. Coordinate Transforms & Visualization
    # =========================================================================
    def publish_map_to_odom_transform(self, map_x, map_y, map_yaw, stamp):
        odom_x, odom_y, odom_yaw = self.last_odom_pose

        # Compute difference: T(map -> odom) = T(map -> base) * T(odom -> base)^-1
        yaw_diff = map_yaw - odom_yaw
        tx = map_x - (odom_x * math.cos(yaw_diff) - odom_y * math.sin(yaw_diff))
        ty = map_y - (odom_x * math.sin(yaw_diff) + odom_y * math.cos(yaw_diff))

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = tx
        t.transform.translation.y = ty
        t.transform.translation.z = 0.0

        q = tf_transformations.quaternion_from_euler(0, 0, yaw_diff)
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t)

    def publish_particles(self, stamp):
        pa = PoseArray()
        pa.header.stamp = stamp
        pa.header.frame_id = 'map'

        for p in self.particles:
            pose = Pose()
            pose.position.x = float(p[0])
            pose.position.y = float(p[1])
            q = tf_transformations.quaternion_from_euler(0, 0, float(p[2]))
            pose.orientation.x = q[0]
            pose.orientation.y = q[1]
            pose.orientation.z = q[2]
            pose.orientation.w = q[3]
            pa.poses.append(pose)

        self.pub_particles.publish(pa)

def main(args=None):
    rclpy.init(args=args)
    node = MonteCarloLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()