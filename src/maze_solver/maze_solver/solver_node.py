import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray

import math

from .maze import maze, start, goal


class MazeSolver(Node):
    def __init__(self):
        super().__init__('maze_solver')

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)
        self.wall_pub = self.create_publisher(MarkerArray, '/walls', 10)
        self.scan_pub = self.create_publisher(Marker, '/scan', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        # Exploration state
        self.current = start
        self.visited = set()
        self.stack = [start]
        self.goal = goal
        self.goal_reached = False

        # Motion state
        self.target_cell = None
        self.progress = 0.0
        self.speed = 0.08

        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.rot_speed = 0.08

        self.state = "ROTATE"

        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        self.publish_map()
        self.publish_walls()
        self.move_robot()

    # ---------------- MAP ----------------
    def publish_map(self):
        grid = OccupancyGrid()
        grid.header.frame_id = "map"

        rows = len(maze)
        cols = len(maze[0])

        grid.info.resolution = 1.0
        grid.info.width = cols
        grid.info.height = rows

        grid.data = [100 if cell == 1 else 0 for row in maze for cell in row]

        self.map_pub.publish(grid)

    # ---------------- WALLS ----------------
    def publish_walls(self):
        marker_array = MarkerArray()
        marker_id = 0

        for i, row in enumerate(maze):
            for j, cell in enumerate(row):
                if cell == 1:
                    marker = Marker()
                    marker.header.frame_id = "map"
                    marker.header.stamp = self.get_clock().now().to_msg()

                    marker.id = marker_id
                    marker.type = Marker.CUBE
                    marker.action = Marker.ADD

                    marker.pose.position.x = float(j)
                    marker.pose.position.y = float(i)
                    marker.pose.position.z = 0.5

                    marker.scale.x = 1.0
                    marker.scale.y = 1.0
                    marker.scale.z = 1.0

                    marker.color.r = 0.3
                    marker.color.g = 0.3
                    marker.color.b = 0.3
                    marker.color.a = 1.0

                    marker_array.markers.append(marker)
                    marker_id += 1

        self.wall_pub.publish(marker_array)

    # ---------------- SCAN ----------------
    def publish_scan(self, x, y, yaw):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = "scan"
        marker.id = 0
        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.ADD

        marker.scale.x = marker.scale.y = marker.scale.z = 1.0

        marker.color.r = 0.0
        marker.color.g = 0.5
        marker.color.b = 1.0
        marker.color.a = 0.5

        max_range = 5.0
        angle_step = 5

        endpoints = []

        for angle in range(-60, 61, angle_step):
            rad = yaw + math.radians(angle)

            hit_x, hit_y = y, x

            for d in [i * 0.1 for i in range(int(max_range * 10))]:
                nx = y + d * math.cos(rad)
                ny = x + d * math.sin(rad)

                gx, gy = int(ny), int(nx)

                if gx < 0 or gy < 0 or gx >= len(maze) or gy >= len(maze[0]):
                    break

                if maze[gx][gy] == 1:
                    hit_x, hit_y = nx, ny
                    break

                hit_x, hit_y = nx, ny

            endpoints.append((hit_x, hit_y))

        for i in range(len(endpoints) - 1):
            x1, y1 = endpoints[i]
            x2, y2 = endpoints[i + 1]

            p0 = Pose().position
            p0.x, p0.y = y, x

            p1 = Pose().position
            p1.x, p1.y = x1, y1

            p2 = Pose().position
            p2.x, p2.y = x2, y2

            marker.points.extend([p0, p1, p2])

        self.scan_pub.publish(marker)

    # ---------------- HELPERS ----------------
    def get_neighbors(self, x, y):
        directions = [(0,1),(1,0),(0,-1),(-1,0)]
        return [(x+dx, y+dy) for dx,dy in directions
                if 0 <= x+dx < len(maze) and 0 <= y+dy < len(maze[0])
                and maze[x+dx][y+dy] == 0]

    def get_yaw(self, x1, y1, x2, y2):
        return math.atan2(x2 - x1, y2 - y1)

    def normalize_angle(self, angle):
        while angle > math.pi: angle -= 2 * math.pi
        while angle < -math.pi: angle += 2 * math.pi
        return angle

    # ---------------- ROBOT ----------------
    def move_robot(self):
        if self.goal_reached:
            return

        x, y = self.current

        # -------- SELECT TARGET ONLY ONCE --------
        if self.target_cell is None:
            self.visited.add((x, y))

            neighbors = self.get_neighbors(x, y)
            next_moves = [n for n in neighbors if n not in self.visited]

            if next_moves:
                self.target_cell = next_moves[0]
                self.stack.append(self.target_cell)
            else:
                if len(self.stack) > 1:
                    self.stack.pop()
                self.target_cell = self.stack[-1]

            tx, ty = self.target_cell
            self.target_yaw = self.get_yaw(x, y, tx, ty)

        tx, ty = self.target_cell

        # -------- ROTATE --------
        if self.state == "ROTATE":
            diff = self.normalize_angle(self.target_yaw - self.current_yaw)

            if abs(diff) < 0.05:
                self.state = "MOVE"
            else:
                self.current_yaw += self.rot_speed * (1 if diff > 0 else -1)

        # -------- MOVE --------
        elif self.state == "MOVE":
            self.progress += self.speed

            if self.progress >= 1.0:
                self.progress = 0.0
                self.current = self.target_cell
                self.target_cell = None
                self.state = "ROTATE"

                if self.current == self.goal:
                    self.goal_reached = True
                    self.get_logger().info("Goal reached!")
                    return

        # -------- INTERPOLATION --------
        interp_x = x + (tx - x) * self.progress
        interp_y = y + (ty - y) * self.progress

        self.publish_scan(interp_x, interp_y, self.current_yaw)

        qz = math.sin(self.current_yaw / 2.0)
        qw = math.cos(self.current_yaw / 2.0)

        t = TransformStamped()
        t.header.frame_id = "map"
        t.child_frame_id = "base_link"
        t.header.stamp = self.get_clock().now().to_msg()

        t.transform.translation.x = float(interp_y)
        t.transform.translation.y = float(interp_x)
        t.transform.translation.z = 0.2

        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = MazeSolver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
