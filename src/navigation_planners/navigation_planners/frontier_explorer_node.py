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

class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer_node')

        # --- Parameters ---
        self.min_frontier_size = 15     
        self.exploration_timer = 5.0    

        # --- State ---
        self.map_data = None
        self.map_info = None

        # --- TF Setup ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- ROS 2 Interfaces ---
        self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # --- State Machine & Spin Parameters ---
        self.state = 'WAITING'
        self.spin_duration = 15.0  # Seconds
        self.spin_speed = 0.3     # Rad/s
        self.spin_start_time = None

        # A fast 10Hz timer for smooth motor control during the spin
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
            return t.transform.translation.x, t.transform.translation.y
        except TransformException as ex:
            return None, None

    # =========================================================================
    # Phase 1: Initialization Spin
    # =========================================================================
    def spin_callback(self):
        if self.state == 'WAITING':
            if self.map_data is not None and self.get_robot_pose()[0] is not None:
                self.state = 'SPINNING'
                self.spin_start_time = self.get_clock().now()
                self.get_logger().info("Map received! Executing 360-degree initialization spin...")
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

    # =========================================================================
    # Phase 2: Wavefront Exploration (Clearance-Aware)
    # =========================================================================
    def explore_callback(self):
        if self.map_data is None:
            return

        rx, ry = self.get_robot_pose()
        if rx is None:
            return

        res = self.map_info.resolution
        
        # --- 1. Identify Regions & Calculate Clearance ---
        free_space = (self.map_data == 0)
        unknown_space = (self.map_data == -1)

        # Calculates distance from every free cell to the nearest wall/void in meters
        clearance_map = ndimage.distance_transform_edt(free_space) * res

        # --- 2. Vectorized Wavefront ---
        struct = ndimage.generate_binary_structure(2, 1)
        dilated_unknown = ndimage.binary_dilation(unknown_space, structure=struct)
        frontier_mask = free_space & dilated_unknown

        # --- 3. Clustering & End-of-Exploration Trigger ---
        labeled_array, num_features = ndimage.label(frontier_mask, structure=struct)
        
        if num_features == 0:
            self.get_logger().info("Environment fully enclosed by barricades. Exploration complete!")
            self.get_logger().info("Returning to starting position (0, 0)...")
            
            self.explore_timer.cancel()
            
            home_goal = PoseStamped()
            home_goal.header.stamp = self.get_clock().now().to_msg()
            home_goal.header.frame_id = 'map'
            home_goal.pose.position.x = 0.0
            home_goal.pose.position.y = 0.0
            home_goal.pose.orientation.w = 1.0
            self.pub_goal.publish(home_goal)
            
            return

        # --- 4. Find Best Frontier & Apply Clearance Safe-Search ---
        best_goal = None
        min_distance = float('inf')
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y

        for label_idx in range(1, num_features + 1):
            cluster = (labeled_array == label_idx)
            
            if np.sum(cluster) < self.min_frontier_size:
                continue

            center_y_cell, center_x_cell = ndimage.center_of_mass(cluster)
            target_x = (center_x_cell * res) + origin_x
            target_y = (center_y_cell * res) + origin_y

            dist = math.hypot(target_x - rx, target_y - ry)

            if dist < min_distance:
                start_x, start_y = int(center_x_cell), int(center_y_cell)
                # Spiral outward up to 0.6m looking for a spot that beats A*'s 0.2m inflation
                search_radius = int(0.6 / res) 
                
                safe_found = False
                for r in range(1, search_radius + 1):
                    for dx in range(-r, r + 1):
                        for dy in range(-r, r + 1):
                            if abs(dx) == r or abs(dy) == r:
                                check_x, check_y = start_x + dx, start_y + dy
                                
                                if 0 <= check_x < self.map_info.width and 0 <= check_y < self.map_info.height:
                                    
                                    # Guarantee the cell has at least 0.22m of clearance from EVERYTHING
                                    if clearance_map[check_y, check_x] > 0.22:
                                        safe_x_m = (check_x * res) + origin_x
                                        safe_y_m = (check_y * res) + origin_y
                                        
                                        if math.hypot(safe_x_m - rx, safe_y_m - ry) > 0.1:
                                            min_distance = dist
                                            best_goal = (safe_x_m, safe_y_m)
                                            safe_found = True
                                            break
                        if safe_found:
                            break
                    if safe_found:
                        break
                
                if not safe_found:
                     best_goal = (rx, ry)

        # --- 5. Publish Goal ---
        if best_goal:
            self.get_logger().info(f"Targeting Frontier at X: {best_goal[0]:.2f}, Y: {best_goal[1]:.2f}")
            goal_msg = PoseStamped()
            goal_msg.header.stamp = self.get_clock().now().to_msg()
            goal_msg.header.frame_id = 'map'
            goal_msg.pose.position.x = float(best_goal[0])
            goal_msg.pose.position.y = float(best_goal[1])
            goal_msg.pose.orientation.w = 1.0

            self.pub_goal.publish(goal_msg)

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