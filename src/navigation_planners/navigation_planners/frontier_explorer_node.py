#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import scipy.ndimage as ndimage
import math

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, Twist
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf_transformations import euler_from_quaternion

class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer_node')

        self.min_frontier_size = 15     
        self.exploration_timer = 5.0    

        self.map_data = None
        self.map_info = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # --- State Machine & Spin Parameters ---
        self.state = 'WAITING'
        self.spin_speed = 0.3
        self.spin_duration = 2.0 * math.pi / self.spin_speed  # one full turn, about 21 s
        self.spin_start_time = None

        # --- Anti-Stuck & Blacklist System ---
        self.last_robot_pose = None
        self.last_frontier = None    # Centroid of the frontier behind the current goal
        self.blacklist = []          # Centroids of frontiers that could not be reached
        self.stuck_tolerance = 0.15  # Must move at least 15cm every 5 seconds...
        self.turn_tolerance = 0.30   # ...or turn at least 0.3 rad (turning is progress too)
        self.max_turn_cycles = 3     # A half turn takes about 10 s, so 15 s of turning is too long
        self.turn_cycles = 0
        self.max_failed_rounds = 3   # Finish after this many rounds without a usable goal
        self.failed_rounds = 0

        self.spin_timer = self.create_timer(0.1, self.spin_callback)
        self.explore_timer = None 

        self.get_logger().info("Explorer initialized. Waiting for map to begin SLAM spin...")

    def map_callback(self, msg: OccupancyGrid):
        self.map_info = msg.info
        self.map_data = np.array(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width)
        )

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            q = t.transform.rotation
            _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            return t.transform.translation.x, t.transform.translation.y, yaw
        except TransformException:
            return None, None, None

    def spin_callback(self):
        if self.state == 'WAITING':
            if self.map_data is not None and self.get_robot_pose()[0] is not None:
                self.state = 'SPINNING'
                self.spin_start_time = self.get_clock().now()
                self.get_logger().info("Map received! Executing initialization spin...")
            return

        if self.state == 'SPINNING':
            elapsed = (self.get_clock().now() - self.spin_start_time).nanoseconds / 1e9
            twist = Twist()

            if elapsed < self.spin_duration:
                twist.angular.z = self.spin_speed
                self.pub_cmd_vel.publish(twist)
            else:
                twist.angular.z = 0.0
                self.pub_cmd_vel.publish(twist)
                
                self.get_logger().info("Initial spin complete. Commencing frontier exploration!")
                self.state = 'EXPLORING'
                
                self.spin_timer.cancel()
                self.explore_timer = self.create_timer(self.exploration_timer, self.explore_callback)

    def finish_exploration(self, reason):
        """Stop exploring and drive back to the start (origin of the SLAM map)."""
        self.get_logger().info(f'{reason} Exploration complete!')
        self.get_logger().info("Returning to starting position (0, 0)...")
        self.explore_timer.cancel()

        home_goal = PoseStamped()
        home_goal.header.stamp = self.get_clock().now().to_msg()
        home_goal.header.frame_id = 'map'
        home_goal.pose.position.x = 0.0
        home_goal.pose.position.y = 0.0
        home_goal.pose.orientation.w = 1.0
        self.pub_goal.publish(home_goal)

    # =========================================================================
    # Phase 2: Wavefront Exploration (Clearance-Aware & Auto-Recovering)
    # =========================================================================
    def explore_callback(self):
        if self.map_data is None:
            return

        rx, ry, ryaw = self.get_robot_pose()
        if rx is None:
            return

        # --- Stuck Detection System ---
        if self.last_robot_pose is not None and self.last_frontier is not None:
            last_rx, last_ry, last_ryaw = self.last_robot_pose
            dist_moved = math.hypot(rx - last_rx, ry - last_ry)
            turned = abs(math.atan2(math.sin(ryaw - last_ryaw), math.cos(ryaw - last_ryaw)))

            if dist_moved >= self.stuck_tolerance:
                self.turn_cycles = 0
                self.failed_rounds = 0
            elif turned >= self.turn_tolerance and self.turn_cycles < self.max_turn_cycles:
                self.turn_cycles += 1  # Turning on the spot, not stuck
            else:
                self.get_logger().warn("Robot is STUCK! Blacklisting the current frontier.")
                self.blacklist.append(self.last_frontier)
                self.last_frontier = None
                self.turn_cycles = 0

        self.last_robot_pose = (rx, ry, ryaw)

        res = self.map_info.resolution
        
        # FIX 1: Tolerate SLAM noise (0 to 10 is considered free space)
        free_space = (self.map_data >= 0) & (self.map_data <= 10)
        unknown_space = (self.map_data == -1)
        clearance_map = ndimage.distance_transform_edt(free_space) * res

        struct = ndimage.generate_binary_structure(2, 1)
        dilated_unknown = ndimage.binary_dilation(unknown_space, structure=struct)
        frontier_mask = free_space & dilated_unknown

        # Group with 8-connectivity. A diagonal frontier is a chain of cells that touch only
        # at their corners, so 4-connectivity would split it into single cells.
        labeled_array, num_features = ndimage.label(frontier_mask, structure=np.ones((3, 3)))
        
        # Tiny leftover clusters are noise. They must not keep the exploration running.
        cluster_sizes = np.bincount(labeled_array.ravel())[1:]
        if not np.any(cluster_sizes >= self.min_frontier_size):
            self.finish_exploration('No frontier of useful size left.')
            return

        best_goal = None
        best_frontier = None
        min_distance = float('inf')
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y

        for label_idx in range(1, num_features + 1):
            if cluster_sizes[label_idx - 1] < self.min_frontier_size:
                continue

            cluster = (labeled_array == label_idx)
            center_y_cell, center_x_cell = ndimage.center_of_mass(cluster)
            target_x = (center_x_cell * res) + origin_x
            target_y = (center_y_cell * res) + origin_y

            dist_to_robot = math.hypot(target_x - rx, target_y - ry)
            
            # FIX 2: Relaxed Phantom filter to 0.25m
            if dist_to_robot < 0.25:
                continue
            
            # FIX 3: Shrink Blacklist radius to 0.4m
            is_blacklisted = any(math.hypot(target_x - bx, target_y - by) < 0.4 for bx, by in self.blacklist)
            if is_blacklisted:
                continue

            if dist_to_robot < min_distance:
                start_x, start_y = int(center_x_cell), int(center_y_cell)
                search_radius = int(0.6 / res) 
                
                safe_found = False
                for r in range(1, search_radius + 1):
                    for dx in range(-r, r + 1):
                        for dy in range(-r, r + 1):
                            if abs(dx) == r or abs(dy) == r:
                                check_x, check_y = start_x + dx, start_y + dy
                                
                                if 0 <= check_x < self.map_info.width and 0 <= check_y < self.map_info.height:
                                    if clearance_map[check_y, check_x] > 0.22:
                                        safe_x_m = (check_x * res) + origin_x
                                        safe_y_m = (check_y * res) + origin_y
                                        
                                        if math.hypot(safe_x_m - rx, safe_y_m - ry) > 0.3:
                                            min_distance = dist_to_robot
                                            best_goal = (safe_x_m, safe_y_m)
                                            best_frontier = (target_x, target_y)
                                            safe_found = True
                                            break
                        if safe_found: break
                    if safe_found: break

        # FIX 4: Auto-Recovery Fallback
        if best_goal:
            self.last_frontier = best_frontier
            self.get_logger().info(f"Targeting Frontier at X: {best_goal[0]:.2f}, Y: {best_goal[1]:.2f}")
            
            goal_msg = PoseStamped()
            goal_msg.header.stamp = self.get_clock().now().to_msg()
            goal_msg.header.frame_id = 'map'
            goal_msg.pose.position.x = float(best_goal[0])
            goal_msg.pose.position.y = float(best_goal[1])
            goal_msg.pose.orientation.w = 1.0

            self.pub_goal.publish(goal_msg)
        else:
            # If we reach this point, frontiers exist but ALL were rejected.
            self.get_logger().info("Valid frontiers found, but all were filtered (too close or blacklisted).")
            self.last_frontier = None
            self.failed_rounds += 1
            if self.failed_rounds >= self.max_failed_rounds:
                self.finish_exploration('The remaining frontiers cannot be reached.')
                return
            if len(self.blacklist) > 0:
                self.get_logger().warn("Stranded! Wiping blacklist memory to force recovery...")
                self.blacklist = []

def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()