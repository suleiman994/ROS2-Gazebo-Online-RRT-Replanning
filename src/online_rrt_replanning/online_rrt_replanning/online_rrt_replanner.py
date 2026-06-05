import csv
import math
import time
from pathlib import Path

import numpy as np

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped, PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from gazebo_msgs.srv import SpawnEntity

from ament_index_python.packages import get_package_share_directory

from online_rrt_replanning.map_loader import OccupancyGridMap
from online_rrt_replanning.dynamic_world import DynamicPlanningWorld
from online_rrt_replanning.rrt_planner import rrt_plan, path_length
from online_rrt_replanning.pure_pursuit import PurePursuitFollower
from online_rrt_replanning.plot_results import save_outputs


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class OnlineRRTReplanner(Node):
    def __init__(self):
        super().__init__("online_rrt_replanner")

        self.declare_parameter("map_yaml", "")
        self.declare_parameter("output_dir", "results")
        self.declare_parameter("run_name", "online_rrt_run_01")
        self.declare_parameter("frame_id", "odom")

        self.declare_parameter("inflation_radius_m", 0.20)
        self.declare_parameter("dynamic_obstacle_radius", 0.28)
        self.declare_parameter("spawn_obstacles_in_gazebo", True)

        self.declare_parameter("max_iter", 2000)
        self.declare_parameter("step_size", 0.25)
        self.declare_parameter("goal_sample_rate", 0.20)
        self.declare_parameter("seed", 7)

        self.declare_parameter("lookahead_distance", 0.30)
        self.declare_parameter("max_linear_velocity", 0.16)
        self.declare_parameter("max_angular_velocity", 1.2)
        self.declare_parameter("goal_tolerance", 0.12)

        self.declare_parameter("replan_period_s", 1.5)
        self.declare_parameter("timeout_s", 180.0)

        self.output_dir = Path(self.get_parameter("output_dir").value)
        self.run_name = self.get_parameter("run_name").value
        self.frame_id = self.get_parameter("frame_id").value

        map_yaml = self.get_parameter("map_yaml").value

        if map_yaml == "":
            tb3_nav_share = get_package_share_directory("turtlebot3_navigation2")
            map_yaml = str(Path(tb3_nav_share) / "map" / "map.yaml")

        self.occ_map = OccupancyGridMap.from_yaml(
            map_yaml,
            inflation_radius_m=float(self.get_parameter("inflation_radius_m").value),
            unknown_as_obstacle=True,
        )

        self.world = DynamicPlanningWorld(self.occ_map)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.path_pub = self.create_publisher(RosPath, "/online_rrt/path", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/online_rrt/markers", 10)

        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)
        self.clicked_sub = self.create_subscription(PointStamped, "/clicked_point", self.clicked_point_callback, 10)

        self.spawn_client = self.create_client(SpawnEntity, "/spawn_entity")

        self.timer = self.create_timer(0.05, self.control_loop)
        self.marker_timer = self.create_timer(0.5, self.publish_markers)

        self.latest_pose = None
        self.latest_min_scan = float("nan")
        self.goal = None

        self.follower = PurePursuitFollower(
            lookahead_distance=float(self.get_parameter("lookahead_distance").value),
            max_linear_velocity=float(self.get_parameter("max_linear_velocity").value),
            max_angular_velocity=float(self.get_parameter("max_angular_velocity").value),
            goal_tolerance=float(self.get_parameter("goal_tolerance").value),
        )

        self.current_path = None
        self.current_tree = None
        self.replan_count = 0
        self.replan_events = []

        self.started_time = time.time()
        self.last_replan_time = 0.0
        self.finished = False
        self.success = False
        self.saved = False

        self.trajectory = []
        self.cmd_log = []
        self.scan_log = []
        self.replan_times = []

        self.get_logger().info("Online RRT replanner started.")
        self.get_logger().info("Use RViz 2D Goal Pose to publish /goal_pose.")
        self.get_logger().info("Use RViz Publish Point to add obstacles on /clicked_point.")
        self.get_logger().info("Do not run Nav2.")

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = yaw_from_quaternion(q)
        self.latest_pose = np.array([float(p.x), float(p.y), yaw], dtype=float)

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges, dtype=float)
        ranges = ranges[np.isfinite(ranges)]
        ranges = ranges[ranges > msg.range_min]

        if len(ranges) > 0:
            self.latest_min_scan = float(np.min(ranges))

    def goal_callback(self, msg):
        self.goal = np.array([msg.pose.position.x, msg.pose.position.y], dtype=float)

        nearest_goal = self.occ_map.nearest_free_world(self.goal)

        if nearest_goal is not None:
            self.goal = nearest_goal

        self.get_logger().info(f"New goal received: {self.goal}")
        self.request_replan("new_goal")

    def clicked_point_callback(self, msg):
        radius = float(self.get_parameter("dynamic_obstacle_radius").value)

        x = float(msg.point.x)
        y = float(msg.point.y)

        self.world.add_circle_obstacle(x, y, radius)

        self.get_logger().warn(f"Added dynamic obstacle at x={x:.3f}, y={y:.3f}, r={radius:.3f}")

        if bool(self.get_parameter("spawn_obstacles_in_gazebo").value):
            self.spawn_cylinder_obstacle(x, y, radius)

        self.request_replan("new_obstacle")

    def spawn_cylinder_obstacle(self, x, y, radius):
        if not self.spawn_client.service_is_ready():
            self.get_logger().warn("Gazebo /spawn_entity service not ready. Obstacle is still virtual for planner.")
            return

        name = f"online_obstacle_{len(self.world.dynamic_obstacles)}"

        sdf = f"""
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="link">
      <collision name="collision">
        <geometry>
          <cylinder>
            <radius>{radius}</radius>
            <length>0.6</length>
          </cylinder>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <cylinder>
            <radius>{radius}</radius>
            <length>0.6</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>1 0 0 1</ambient>
          <diffuse>1 0 0 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

        req = SpawnEntity.Request()
        req.name = name
        req.xml = sdf
        req.robot_namespace = ""
        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y)
        req.initial_pose.position.z = 0.3
        req.reference_frame = "world"

        self.spawn_client.call_async(req)

    def request_replan(self, reason):
        if self.latest_pose is None or self.goal is None:
            return

        self.compute_replan(reason)

    def path_blocked(self):
        if self.current_path is None or len(self.current_path) < 2:
            return True

        for i in range(1, len(self.current_path)):
            if not self.world.segment_is_free(self.current_path[i - 1], self.current_path[i]):
                return True

        return False

    def compute_replan(self, reason):
        if self.latest_pose is None or self.goal is None:
            return False

        start = self.latest_pose[:2].copy()
        start_free = self.occ_map.nearest_free_world(start)

        if start_free is None:
            self.get_logger().error("Could not find free current pose for replanning.")
            return False

        t0 = time.time()

        result = rrt_plan(
            world=self.world,
            start=start_free,
            goal=self.goal,
            max_iter=int(self.get_parameter("max_iter").value),
            step_size=float(self.get_parameter("step_size").value),
            goal_sample_rate=float(self.get_parameter("goal_sample_rate").value),
            seed=int(self.get_parameter("seed").value) + self.replan_count,
        )

        if not result["success"]:
            self.get_logger().error(f"Replanning failed. reason={reason}")
            self.publish_stop()
            return False

        self.current_path = result["path"]
        self.current_tree = result
        self.follower.set_path(self.current_path)

        dt = time.time() - t0

        self.replan_count += 1
        self.replan_times.append(result["planning_time"])

        self.replan_events.append({
            "time": time.time() - self.started_time,
            "pose": start.copy(),
            "reason": reason,
            "planning_time": result["planning_time"],
            "path_length": result["path_length"],
            "tree_nodes": len(result["nodes"]),
        })

        self.last_replan_time = time.time()

        self.get_logger().info(
            f"Replan #{self.replan_count} reason={reason} "
            f"planning={result['planning_time']*1000.0:.2f} ms "
            f"nodes={len(result['nodes'])} "
            f"path={result['path_length']:.3f} m"
        )

        self.publish_path()

        return True

    def publish_stop(self):
        msg = Twist()
        self.cmd_pub.publish(msg)

    def publish_path(self):
        if self.current_path is None:
            return

        msg = RosPath()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()

        for p in self.current_path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(p[0])
            pose.pose.position.y = float(p[1])
            pose.pose.position.z = 0.02
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.path_pub.publish(msg)

    def publish_markers(self):
        arr = MarkerArray()

        # Obstacles
        for i, obs in enumerate(self.world.dynamic_obstacles):
            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "online_obstacles"
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(obs["center"][0])
            m.pose.position.y = float(obs["center"][1])
            m.pose.position.z = 0.30
            m.pose.orientation.w = 1.0
            m.scale.x = 2.0 * float(obs["radius"])
            m.scale.y = 2.0 * float(obs["radius"])
            m.scale.z = 0.60
            m.color.r = 1.0
            m.color.g = 0.0
            m.color.b = 0.0
            m.color.a = 0.65
            arr.markers.append(m)

        # Goal
        if self.goal is not None:
            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "online_goal"
            m.id = 10000
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(self.goal[0])
            m.pose.position.y = float(self.goal[1])
            m.pose.position.z = 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = 0.25
            m.scale.y = 0.25
            m.scale.z = 0.25
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 0.0
            m.color.a = 0.8
            arr.markers.append(m)

        self.marker_pub.publish(arr)

    def control_loop(self):
        if self.finished:
            return

        if self.latest_pose is None:
            return

        now = time.time()
        elapsed = now - self.started_time

        self.trajectory.append([
            self.latest_pose[0],
            self.latest_pose[1],
            self.latest_pose[2],
            elapsed,
        ])

        self.scan_log.append([
            elapsed,
            self.latest_min_scan,
        ])

        if elapsed > float(self.get_parameter("timeout_s").value):
            self.get_logger().warn("Timeout reached.")
            self.finished = True
            self.success = False
            self.publish_stop()
            self.save_results()
            return

        if self.goal is None:
            self.publish_stop()
            return

        if self.current_path is None:
            self.compute_replan("initial_plan")
            return

        if self.path_blocked():
            self.get_logger().warn("Current path blocked. Replanning.")
            ok = self.compute_replan("path_blocked")

            if not ok:
                self.publish_stop()
                return

        replan_period = float(self.get_parameter("replan_period_s").value)

        if now - self.last_replan_time > replan_period:
            self.compute_replan("periodic_update")

        v, w, reached = self.follower.compute_cmd(self.latest_pose)

        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

        self.cmd_log.append([
            elapsed,
            v,
            w,
        ])

        if reached:
            self.get_logger().info("Goal reached.")
            self.finished = True
            self.success = True
            self.publish_stop()
            self.save_results()

    def save_results(self):
        if self.saved:
            return

        self.saved = True

        output_dir = Path(self.output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)

        trajectory = np.array(self.trajectory, dtype=float)

        executed_path_length = 0.0

        if len(trajectory) > 1:
            executed_path_length = float(
                np.sum(np.linalg.norm(np.diff(trajectory[:, :2], axis=0), axis=1))
            )

        final_error = float("inf")

        if self.goal is not None and len(trajectory) > 0:
            final_error = float(np.linalg.norm(trajectory[-1, :2] - self.goal))

        min_scan = float("nan")

        if len(self.scan_log) > 0:
            scan_arr = np.array(self.scan_log, dtype=float)
            min_scan = float(np.nanmin(scan_arr[:, 1]))

        cmd_smoothness = 0.0

        if len(self.cmd_log) > 1:
            cmd_arr = np.array(self.cmd_log, dtype=float)
            du = np.diff(cmd_arr[:, 1:3], axis=0)
            cmd_smoothness = float(np.sum(np.linalg.norm(du, axis=1) ** 2))

        avg_replan_time_ms = 0.0

        if len(self.replan_times) > 0:
            avg_replan_time_ms = float(np.mean(self.replan_times) * 1000.0)

        metrics = {
            "success": self.success,
            "replan_count": self.replan_count,
            "executed_path_length_m": f"{executed_path_length:.3f}",
            "minimum_lidar_range_m": f"{min_scan:.3f}",
            "final_goal_error_m": f"{final_error:.3f}",
            "cmd_smoothness": f"{cmd_smoothness:.6f}",
            "avg_replan_time_ms": f"{avg_replan_time_ms:.3f}",
            "dynamic_obstacles": len(self.world.dynamic_obstacles),
            "samples": len(trajectory),
        }

        # trajectory CSV
        with open(output_dir / f"{self.run_name}_trajectory.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["x", "y", "yaw", "t"])
            writer.writerows(self.trajectory)

        # replan CSV
        with open(output_dir / f"{self.run_name}_replans.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time", "x", "y", "reason", "planning_time_ms", "path_length", "tree_nodes"])

            for ev in self.replan_events:
                writer.writerow([
                    ev["time"],
                    ev["pose"][0],
                    ev["pose"][1],
                    ev["reason"],
                    ev["planning_time"] * 1000.0,
                    ev["path_length"],
                    ev["tree_nodes"],
                ])

        # summary
        with open(output_dir / f"{self.run_name}_summary.txt", "w") as f:
            f.write("Online RRT Replanning Summary\n")
            f.write("=============================\n")
            for k, v in metrics.items():
                f.write(f"{k}: {v}\n")

        save_outputs(
            output_dir=output_dir,
            run_name=self.run_name,
            trajectory=self.trajectory,
            cmd_log=self.cmd_log,
            scan_log=self.scan_log,
            replan_events=self.replan_events,
            obstacles=self.world.dynamic_obstacles,
            goal=self.goal,
        )

        self.get_logger().info(f"Saved results in {output_dir}")


def main(args=None):
    rclpy.init(args=args)

    node = OnlineRRTReplanner()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user.")
        node.publish_stop()
        node.save_results()
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
