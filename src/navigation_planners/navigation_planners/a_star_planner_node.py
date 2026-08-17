#!/usr/bin/env python3
"""
Global A* Path Planner Node for ROS 2
--------------------------------------
Subscribes : /map        (nav_msgs/OccupancyGrid)
             /goal_pose  (geometry_msgs/PoseStamped)
Publishes  : /global_plan (nav_msgs/Path)

Description:
  1. Receives an OccupancyGrid map and inflates obstacles according to ROBOT_RADIUS.
  2. Receives a target goal pose on /goal_pose (e.g. from RViz 2D Goal Pose).
  3. Looks up the robot's current pose in the 'map' frame using TF2.
  4. Correctly handles map rotational offset (yaw) in world<->map transformations.
  5. Includes nearest-free-cell recovery if start/goal is in an inflated region.
  6. Runs 8-connected A* search to compute an optimal obstacle-free path.
  7. Downsamples waypoints for smooth Potential Field local navigation.
"""

import math
import heapq
import rclpy
from rclpy.node import Node

import numpy as np
from scipy.ndimage import distance_transform_edt

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
import tf2_ros
from tf_transformations import euler_from_quaternion
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

# ── Tunable Parameters ────────────────────────────────────────────────────────
GOAL_TOPIC = '/goal_pose'      # Topic for goal input
GLOBAL_PLAN_TOPIC = '/global_plan'

ROBOT_RADIUS = 0.20            # [m] Safety inflation around walls (Adjusted for narrow paths)
OCCUPANCY_THRESHOLD = 50       # Grid cell values > this are considered obstacles (0-100)

WAYPOINT_SPACING = 0.40        # [m] Target distance between downsampled waypoints
# ──────────────────────────────────────────────────────────────────────────────


class NodeAStar:
    """Helper class representing a node in the A* grid search."""
    def __init__(self, x, y, g=0.0, h=0.0, parent=None):
        self.x = x
        self.y = y
        self.g = g
        self.h = h
        self.f = g + h
        self.parent = parent

    def __lt__(self, other):
        return self.f < other.f


class AStarPlannerNode(Node):

    def __init__(self):
        super().__init__('a_star_planner_node')

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # Subscribers
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )
        self.goal_sub = self.create_subscription(
            PoseStamped,
            GOAL_TOPIC,
            self.goal_callback,
            10
        )

        # Publisher
        self.path_pub = self.create_publisher(Path, GLOBAL_PLAN_TOPIC, 10)

        # TF2 Setup
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Internal Map State
        self.map_data = None
        self.map_info = None
        self.map_yaw = 0.0
        self.inflated_grid = None  # 2D array: True = obstacle/inflated, False = free ([x][y])

        self.get_logger().info(
            f'A* Planner initialized. Subscribed to /map and {GOAL_TOPIC}. '
            f'Publishing path to {GLOBAL_PLAN_TOPIC}.')

    # ── Map Processing & Inflation ────────────────────────────────────────────

    def map_callback(self, msg: OccupancyGrid):
        """Processes the incoming map and creates an inflated binary obstacle grid."""
        self.map_data = msg.data
        self.map_info = msg.info

        # Extract map origin yaw angle from quaternion
        q = self.map_info.origin.orientation
        _, _, self.map_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

        width = self.map_info.width
        height = self.map_info.height
        res = self.map_info.resolution

        # Determine inflation cell radius
        inflation_cells = int(math.ceil(ROBOT_RADIUS / res))

        # OccupancyGrid.data is row-major: idx = y * width + x  ->  reshape (height, width)
        grid = np.array(self.map_data, dtype=np.int16).reshape((height, width))
        blocked = (grid >= OCCUPANCY_THRESHOLD) | (grid == -1)  # unknown (-1) treated as obstacle

        # Vectorized inflation via distance transform.
        # (Previously: a triple-nested pure-Python loop that scanned a full window around
        # EVERY obstacle/unknown cell -- for a typical map this is hundreds of thousands of
        # interpreted-Python iterations, taking multi-second, single-core-pegging CPU time on
        # every map update. That spike, running on the same onboard computer as amcl, was
        # starving other processes' real-time scan/TF processing. distance_transform_edt does
        # the equivalent work in one vectorized C call, in milliseconds.)
        dist_cells = distance_transform_edt(~blocked)
        inflated = dist_cells <= inflation_cells

        # Convert from (height, width) row-major back to this node's [x][y] convention
        self.inflated_grid = inflated.T

        self.get_logger().info(
            f'Map received ({width}x{height} @ {res:.3f}m/cell, Yaw: {self.map_yaw:.3f} rad). '
            f'Grid inflated with radius {ROBOT_RADIUS}m.')

    # ── Rotational Map <-> World Coordinate Transformations ───────────────────

    def world_to_map(self, wx, wy):
        """Convert world coordinates (meters) to map grid indices (x, y) accounting for Map Yaw."""
        if self.map_info is None:
            return None, None

        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        res = self.map_info.resolution

        # 1. Translate relative to origin
        dx = wx - ox
        dy = wy - oy

        # 2. Rotate back by -map_yaw angle
        cos_t = math.cos(-self.map_yaw)
        sin_t = math.sin(-self.map_yaw)

        x_rot = dx * cos_t - dy * sin_t
        y_rot = dx * sin_t + dy * cos_t

        # 3. Scale by resolution to get grid cell indices
        mx = int(x_rot / res)
        my = int(y_rot / res)

        if 0 <= mx < self.map_info.width and 0 <= my < self.map_info.height:
            return mx, my
        return None, None

    def map_to_world(self, mx, my):
        """Convert map grid indices (x, y) to world coordinates (meters) accounting for Map Yaw."""
        if self.map_info is None:
            return None, None

        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        res = self.map_info.resolution

        # Center of cell in unrotated grid space
        x_cell = (mx + 0.5) * res
        y_cell = (my + 0.5) * res

        # Rotate forward by map_yaw angle
        cos_t = math.cos(self.map_yaw)
        sin_t = math.sin(self.map_yaw)

        wx = ox + (x_cell * cos_t - y_cell * sin_t)
        wy = oy + (x_cell * sin_t + y_cell * cos_t)

        return wx, wy

    # ── Nearest Free Cell Recovery ────────────────────────────────────────────

    def find_nearest_free_cell(self, mx, my, max_radius_m=0.5):
        """
        If (mx, my) sits in an obstacle or inflated region, search in an expanding square
        to find the closest free walkable cell within max_radius_m.
        """
        if not self.inflated_grid[mx][my]:
            return mx, my

        res = self.map_info.resolution
        max_search_cells = int(math.ceil(max_radius_m / res))
        width = self.map_info.width
        height = self.map_info.height

        best_cell = None
        min_dist = float('inf')

        for r in range(1, max_search_cells + 1):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = mx + dx, my + dy
                    if 0 <= nx < width and 0 <= ny < height:
                        if not self.inflated_grid[nx][ny]:
                            dist = math.hypot(dx, dy)
                            if dist < min_dist:
                                min_dist = dist
                                best_cell = (nx, ny)
            if best_cell is not None:
                self.get_logger().info(
                    f'Adjusted cell ({mx}, {my}) inside obstacle to nearest free cell {best_cell}.')
                return best_cell

        return None

    # ── Robot TF Lookup ───────────────────────────────────────────────────────

    def _get_robot_pose_in_map(self):
        """Look up current robot pose in the map frame via TF."""
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2))
            rx = t.transform.translation.x
            ry = t.transform.translation.y
            return rx, ry
        except Exception as e:
            self.get_logger().warn(f'Could not lookup robot pose in map frame: {e}')
            return None, None

    # ── A* Core Algorithm ────────────────────────────────────────────────────

    def run_a_star(self, start_grid, goal_grid):
        """Performs 8-connected A* search between start_grid and goal_grid."""
        start_x, start_y = start_grid
        goal_x, goal_y = goal_grid

        open_set = []
        closed_set = set()

        start_node = NodeAStar(start_x, start_y, g=0.0, h=math.hypot(goal_x - start_x, goal_y - start_y))
        heapq.heappush(open_set, start_node)

        g_scores = {(start_x, start_y): 0.0}

        # 8-connected movement vectors (dx, dy, cost)
        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414)
        ]

        while open_set:
            current = heapq.heappop(open_set)

            if (current.x, current.y) == (goal_x, goal_y):
                path = []
                curr = current
                while curr:
                    path.append((curr.x, curr.y))
                    curr = curr.parent
                return path[::-1]  # Return start-to-goal order

            closed_set.add((current.x, current.y))

            for dx, dy, cost in neighbors:
                nx, ny = current.x + dx, current.y + dy

                if not (0 <= nx < self.map_info.width and 0 <= ny < self.map_info.height):
                    continue

                if self.inflated_grid[nx][ny] or (nx, ny) in closed_set:
                    continue

                tentative_g = current.g + cost

                if (nx, ny) not in g_scores or tentative_g < g_scores[(nx, ny)]:
                    g_scores[(nx, ny)] = tentative_g
                    h = math.hypot(goal_x - nx, goal_y - ny)
                    neighbor_node = NodeAStar(nx, ny, g=tentative_g, h=h, parent=current)
                    heapq.heappush(open_set, neighbor_node)

        return None  # No path found

    # ── Path Downsampling / Waypoint Filter ──────────────────────────────────

    def downsample_path(self, raw_world_path):
        """Downsamples dense grid path to waypoints spaced by WAYPOINT_SPACING meters."""
        if not raw_world_path or len(raw_world_path) <= 2:
            return raw_world_path

        pruned_path = [raw_world_path[0]]
        accumulated_dist = 0.0

        for i in range(1, len(raw_world_path)):
            prev_pt = raw_world_path[i - 1]
            curr_pt = raw_world_path[i]

            step_dist = math.hypot(curr_pt[0] - prev_pt[0], curr_pt[1] - prev_pt[1])
            accumulated_dist += step_dist

            if accumulated_dist >= WAYPOINT_SPACING:
                pruned_path.append(curr_pt)
                accumulated_dist = 0.0

        # Always include final goal explicitly
        if pruned_path[-1] != raw_world_path[-1]:
            pruned_path.append(raw_world_path[-1])

        return pruned_path

    # ── Goal Callback & Main Logic ───────────────────────────────────────────

    def goal_callback(self, goal_msg: PoseStamped):
        """Processes target goal pose and runs global path planning."""
        if self.map_data is None:
            self.get_logger().error('Received goal pose, but no map is available yet!')
            return

        # 1. Get robot current pose in map frame
        rx, ry = self._get_robot_pose_in_map()
        if rx is None:
            self.get_logger().error('Cannot plan path: Robot pose unavailable.')
            return

        # 2. Extract goal coordinates from message
        gx = goal_msg.pose.position.x
        gy = goal_msg.pose.position.y

        # 3. Convert start and goal to grid coordinates
        start_mx, start_my = self.world_to_map(rx, ry)
        goal_mx, goal_my = self.world_to_map(gx, gy)

        if start_mx is None or goal_mx is None:
            self.get_logger().error('Start or Goal position falls outside the map boundaries!')
            return

        # 4. Check & recover start/goal if inside inflated regions
        valid_start = self.find_nearest_free_cell(start_mx, start_my)
        if valid_start is None:
            self.get_logger().error('Start pose is trapped deep inside an obstacle!')
            return

        valid_goal = self.find_nearest_free_cell(goal_mx, goal_my)
        if valid_goal is None:
            self.get_logger().error('Goal pose is trapped deep inside an obstacle!')
            return

        self.get_logger().info(f'Planning A* Path from ({rx:.2f}, {ry:.2f}) to ({gx:.2f}, {gy:.2f})...')

        # 5. Run A* Algorithm
        grid_path = self.run_a_star(valid_start, valid_goal)

        if not grid_path:
            self.get_logger().error('A* failed to find a valid path to the goal!')
            return

        # 6. Convert grid path back to world coordinates
        raw_world_path = [self.map_to_world(mx, my) for mx, my in grid_path]

        # 7. Downsample path waypoints
        filtered_path = self.downsample_path(raw_world_path)

        # 8. Construct and publish nav_msgs/Path message
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for wx, wy in filtered_path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        # Transfer target orientation onto the final path pose
        if path_msg.poses:
            path_msg.poses[-1].pose.orientation = goal_msg.pose.orientation

        self.path_pub.publish(path_msg)
        self.get_logger().info(
            f'Successfully published global path with {len(filtered_path)} waypoints.')


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlannerNode()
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