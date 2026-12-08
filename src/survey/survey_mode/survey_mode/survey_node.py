import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker
from nav_msgs.msg import OccupancyGrid
from interface.srv import GlobalRelocalize
import math
import random
import re
import subprocess
import sys
import os
import threading
from pathlib import Path
import numpy as np
from datetime import datetime
from action_msgs.msg import GoalStatus
import tf2_ros
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sklearn.cluster import DBSCAN


def resolve_runtime_root_from_db(
    map_database_dir: str,
    env_runtime_root: str | None = None,
) -> Path:
    """Resolve runtime-data root from the indoor map database directory."""
    db_path = Path(map_database_dir).expanduser().resolve()
    if len(db_path.parts) >= 2 and db_path.parts[-2:] == ('maps', 'indoor'):
        return db_path.parents[1]
    if env_runtime_root:
        return Path(env_runtime_root).expanduser().resolve()
    return (Path.home() / 'frogbot2026' / 'runtime-data').resolve()


def resolve_save_script_path(
    configured_script: str,
    module_file: str = __file__,
) -> Path | None:
    """Locate save_mapping_session.sh from configured path, repo ancestors, or cwd."""
    candidates: list[Path] = []
    if configured_script:
        candidates.append(Path(configured_script).expanduser())
    module_path = Path(module_file).resolve()
    for parent in module_path.parents:
        candidates.append(parent / 'scripts' / 'save_mapping_session.sh')
    candidates.append(Path.cwd() / 'scripts' / 'save_mapping_session.sh')
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    return None


def build_unique_survey_map_name(
    prefix: str,
    target_maps_dir: Path,
    now: datetime | None = None,
) -> str:
    """Build a valid, collision-free map bundle directory name."""
    cleaned = re.sub(r'[^A-Za-z0-9_.-]', '_', (prefix or '').strip()).lstrip('_.-')
    if not cleaned:
        cleaned = 'survey'
    timestamp = (now or datetime.now()).strftime('%Y%m%d_%H%M%S')
    base = f'{cleaned[:40]}_{timestamp}'
    candidate = base
    suffix = 1
    while (target_maps_dir / candidate).exists():
        candidate = f'{base}_{suffix}'
        suffix += 1
    return candidate


def should_save_survey_map(
    save_new_map: bool,
    save_map_on_match: bool,
    match_found: bool,
) -> bool:
    """Return True when the survey session should persist a map bundle."""
    return bool(save_new_map and (not match_found or save_map_on_match))

class SurveyNode(Node):
    def __init__(self):
        super().__init__('survey_node')
        
        # Declare parameters
        self.declare_parameter('max_radius', 50.0)
        self.declare_parameter('threshold_x', 200.0)
        self.declare_parameter('confidence_guess', 0.6)
        self.declare_parameter('confidence_confirm', 0.8)
        self.declare_parameter('min_confirm_distance', 5.0)
        self.declare_parameter('map_database_dir', '~/frogbot2026/runtime-data/maps/indoor')
        
        # New parameters
        self.declare_parameter('global_frame_id', 'map')
        self.declare_parameter('robot_base_frame_id', 'base_link')
        self.declare_parameter('nav_to_pose_action', 'navigate_to_pose')
        self.declare_parameter('global_costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('localizer_service', '/localizer/global_relocalize')
        self.declare_parameter('initial_guess_topic', '/survey/initial_guess')
        self.declare_parameter('confirmed_match_topic', '/survey/confirmed_match')
        self.declare_parameter('frontier_min_dist', 1.5)
        self.declare_parameter('frontier_fallback_min_dist', 0.5)
        self.declare_parameter('hypothesis_min_dist', 3.0)
        self.declare_parameter('hypothesis_fallback_min_dist', 0.5)
        self.declare_parameter('max_candidates', 5)
        self.declare_parameter('max_free_cost', 50)
        self.declare_parameter('timer_period', 1.0)
        self.declare_parameter('dbscan_eps', 0.3)
        self.declare_parameter('dbscan_min_samples', 4)
        self.declare_parameter('target_region_radius', 0.5)
        self.declare_parameter('save_new_map', True)
        self.declare_parameter('save_map_on_match', False)
        self.declare_parameter('map_name_prefix', 'survey')
        self.declare_parameter('save_map_script', '~/frogbot2026/scripts/save_mapping_session.sh')
        self.declare_parameter('pre_save_settle_delay', 2.5)
        self.declare_parameter('save_map_timeout', 180.0)
        self.declare_parameter('max_return_home_retries', 5)
        
        self.max_radius = self.get_parameter('max_radius').value
        self.threshold_x = self.get_parameter('threshold_x').value
        self.confidence_guess = self.get_parameter('confidence_guess').value
        self.confidence_confirm = self.get_parameter('confidence_confirm').value
        self.min_confirm_distance = self.get_parameter('min_confirm_distance').value
        self.map_database_dir = os.path.expanduser(self.get_parameter('map_database_dir').value)
        self.global_frame_id = self.get_parameter('global_frame_id').value
        self.robot_base_frame_id = self.get_parameter('robot_base_frame_id').value
        self.nav_to_pose_action = self.get_parameter('nav_to_pose_action').value
        self.global_costmap_topic = self.get_parameter('global_costmap_topic').value
        self.localizer_service = self.get_parameter('localizer_service').value
        self.initial_guess_topic = self.get_parameter('initial_guess_topic').value
        self.confirmed_match_topic = self.get_parameter('confirmed_match_topic').value
        self.frontier_min_dist = self.get_parameter('frontier_min_dist').value
        self.frontier_fallback_min_dist = self.get_parameter('frontier_fallback_min_dist').value
        self.hypothesis_min_dist = self.get_parameter('hypothesis_min_dist').value
        self.hypothesis_fallback_min_dist = self.get_parameter('hypothesis_fallback_min_dist').value
        self.max_candidates = self.get_parameter('max_candidates').value
        self.max_free_cost = self.get_parameter('max_free_cost').value
        self.timer_period = self.get_parameter('timer_period').value
        self.dbscan_eps = self.get_parameter('dbscan_eps').value
        self.dbscan_min_samples = self.get_parameter('dbscan_min_samples').value
        self.target_region_radius = self.get_parameter('target_region_radius').value
        self.save_new_map = bool(self.get_parameter('save_new_map').value)
        self.save_map_on_match = bool(self.get_parameter('save_map_on_match').value)
        self.map_name_prefix = str(self.get_parameter('map_name_prefix').value)
        self.save_map_script = str(self.get_parameter('save_map_script').value)
        self.pre_save_settle_delay = float(self.get_parameter('pre_save_settle_delay').value)
        self.save_map_timeout = float(self.get_parameter('save_map_timeout').value)
        self.max_return_home_retries = int(self.get_parameter('max_return_home_retries').value)
        
        self.state = 'Autonomous_Exploration'
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, self.nav_to_pose_action)
        self.localizer_client = self.create_client(GlobalRelocalize, self.localizer_service)
        
        # Map subscriber
        costmap_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.map_sub = self.create_subscription(OccupancyGrid, self.global_costmap_topic, self.map_callback, costmap_qos)
        self.occupancy_grid = None
        
        # Foxglove Publishers
        marker_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.initial_guess_pub = self.create_publisher(Marker, self.initial_guess_topic, marker_qos)
        self.confirmed_match_pub = self.create_publisher(Marker, self.confirmed_match_topic, marker_qos)
        
        # TF Setup
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Internal state for tracking movement and matching
        self.active_map_area = 0.0
        self.hypothesis_start_x = None
        self.hypothesis_start_y = None
        self.distance_traveled = 0.0
        self.last_x = None
        self.last_y = None
        self.match_found = False
        self.matched_map_name = "None"
        self.target_region_center = None
        self.return_home_retries = 0
        self.save_ready_time = None
        self.save_in_progress = False
        self.save_completed = False
        self.save_thread = None
        self.shutdown_requested = False
        self.map_saved = False
        self.saved_map_name = "None"
        self.saved_map_dir = "None"
        self.map_save_status = "not_run"
        
        # Map database discovery
        self.maps_tested = []
        self.untested_maps = self.discover_maps()
        self.currently_testing_map = None
        self.waiting_for_service = False
        
        # Timer for the state machine
        self.timer = self.create_timer(self.timer_period, self.state_machine_loop)
        
        self.get_logger().info(f"Survey node initialized in state: {self.state}")
        self.goal_active = False

    def discover_maps(self):
        maps = []
        if os.path.exists(self.map_database_dir):
            for map_dir in os.listdir(self.map_database_dir):
                descriptor_path = os.path.join(self.map_database_dir, map_dir, 'localization', 'descriptor_index', 'scan_context.yaml')
                if os.path.isfile(descriptor_path):
                    maps.append(map_dir)
        self.get_logger().info(f"Discovered maps: {maps}")
        return maps

    def map_callback(self, msg: OccupancyGrid):
        self.occupancy_grid = msg
        data = np.array(msg.data)
        free_cells = np.sum(data == 0)
        self.active_map_area = free_cells * (msg.info.resolution ** 2)

    def get_current_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform(self.global_frame_id, self.robot_base_frame_id, rclpy.time.Time())
            return trans.transform.translation.x, trans.transform.translation.y
        except Exception as e:
            self.get_logger().warn(f"TF Lookup failed: {e}")
            return None, None

    def publish_marker(self, publisher, type, r, g, b, x, y):
        marker = Marker()
        marker.header.frame_id = self.global_frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'survey'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0
        marker.color.r = float(r)
        marker.color.g = float(g)
        marker.color.b = float(b)
        marker.color.a = 0.8
        publisher.publish(marker)

    def extract_frontier_points(self):
        if self.occupancy_grid is None:
            return []
        
        info = self.occupancy_grid.info
        w, h = info.width, info.height
        data = np.array(self.occupancy_grid.data).reshape((h, w))
        
        free_cells = (data >= 0) & (data < self.max_free_cost)
        unknown_cells = (data == -1)
        
        up = np.roll(unknown_cells, 1, axis=0); up[0,:] = False
        down = np.roll(unknown_cells, -1, axis=0); down[-1,:] = False
        left = np.roll(unknown_cells, 1, axis=1); left[:,0] = False
        right = np.roll(unknown_cells, -1, axis=1); right[:,-1] = False
        
        frontier_mask = free_cells & (up | down | left | right)
        y_idx, x_idx = np.where(frontier_mask)
        
        current_x, current_y = self.get_current_pose()
        if current_x is None:
            return []

        points = []
        for y, x in zip(y_idx, x_idx):
            wx = info.origin.position.x + (x + 0.5) * info.resolution
            wy = info.origin.position.y + (y + 0.5) * info.resolution
            
            # Check distance from the robot, NOT from the map origin
            dist_to_robot = math.hypot(wx - current_x, wy - current_y)
            
            if dist_to_robot <= self.max_radius and dist_to_robot >= self.frontier_min_dist:
                # points.append((wx, wy))
                points.append((wx, wy, data[y, x])) # append cost DEBUG
        
        # Fallback: Find the furthest point we can if everything is close
        if not points:
            for y, x in zip(y_idx, x_idx):
                wx = info.origin.position.x + (x + 0.5) * info.resolution
                wy = info.origin.position.y + (y + 0.5) * info.resolution
                dist_to_robot = math.hypot(wx - current_x, wy - current_y)
                
                # Absolute minimum distance safety net
                if dist_to_robot >= self.frontier_fallback_min_dist and dist_to_robot <= self.max_radius:
                    # points.append((wx, wy))
                    points.append((wx, wy, data[y, x])) # append cost DEBUG

        return points

    def get_real_frontier_goal(self):
        points = self.extract_frontier_points()
        if not points:
            return None
            
        points_array = np.array(points)
        
        current_x, current_y = self.get_current_pose()
        if current_x is None:
            return None

        region_frontiers = []
        if self.target_region_center is not None:
            for pt in points:
                dist = math.hypot(pt[0] - self.target_region_center[0], pt[1] - self.target_region_center[1])
                if dist <= self.target_region_radius:
                    region_frontiers.append(pt)
            if not region_frontiers:
                self.get_logger().info("Target region has no valid frontiers. Giving up on region.")
                self.target_region_center = None
                
        if self.target_region_center is not None:
            best_target = min(region_frontiers, key=lambda p: p[2])
        else:
            # cluster the frontier points
            # DEBUG remove appended cost
            clustering = DBSCAN(eps=self.dbscan_eps, min_samples=self.dbscan_min_samples).fit(points_array[:, :2])
            labels = clustering.labels_
            
            best_target = None
            best_cost = float('inf')
            best_centroid = None
            
            unique_labels = set(labels)
            for label in unique_labels:
                if label == -1:
                    continue # skip noise points
                    
                cluster_points = points_array[labels == label]
                cluster_size = len(cluster_points)
                centroid_x = np.mean(cluster_points[:, 0])
                centroid_y = np.mean(cluster_points[:, 1])
                distance = math.hypot(centroid_x - current_x, centroid_y - current_y)
                
                # cost-utility
                # we want to minimize distance but maximize the size of the frontier
                cost = distance / (math.sqrt(cluster_size) + 1e-5)
                
                if cost < best_cost:
                    best_cost = cost
                    # Instead of sending the robot to the centroid (which might be in a wall),
                    # pick the actual frontier point in this cluster closest to the centroid
                    distances_to_centroid = np.hypot(cluster_points[:, 0] - centroid_x, cluster_points[:, 1] - centroid_y)
                    best_target = cluster_points[np.argmin(distances_to_centroid)]
                    best_centroid = (centroid_x, centroid_y)
                    
            # fallback if DBSCAN only found noise, just pick the first available point
            if best_target is None:
                best_target = points_array[0]
                self.target_region_center = (best_target[0], best_target[1])
            else:
                self.target_region_center = best_centroid
            self.get_logger().info(f"Selected NEW frontier target region at ({self.target_region_center[0]:.2f}, {self.target_region_center[1]:.2f})")

        # DEBUG log cost
        self.get_logger().info(f"Selected frontier goal at ({best_target[0]:.2f}, {best_target[1]:.2f}) with occupancy cost: {int(best_target[2])}")

        goal = PoseStamped()
        goal.header.frame_id = self.global_frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(best_target[0])
        goal.pose.position.y = float(best_target[1])
        dx = goal.pose.position.x - current_x
        dy = goal.pose.position.y - current_y
        yaw = math.atan2(dy, dx) if (dx != 0.0 or dy != 0.0) else 0.0
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        return goal

    def get_real_hypothesis_goal(self):
        if self.occupancy_grid is None:
            self.get_logger().warn("Cannot generate hypothesis goal: Occupancy grid is missing.", throttle_duration_sec=2.0)
            return None
            
        info = self.occupancy_grid.info
        w, h = info.width, info.height
        data = np.array(self.occupancy_grid.data).reshape((h, w))
        
        # 1. Only filter out completely unknown cells (-1) at first
        y_idx, x_idx = np.where(data >= 0)
        
        current_x, current_y = self.get_current_pose()
        if current_x is None:
            self.get_logger().warn("Cannot generate hypothesis goal: TF lookup for current pose failed.", throttle_duration_sec=2.0)
            return None
            
        points = []
        discarded_costs = [] # Track the costs of points that passed the distance check but failed the cost check

        # Standard check
        for y, x in zip(y_idx, x_idx):
            wx = info.origin.position.x + (x + 0.5) * info.resolution
            wy = info.origin.position.y + (y + 0.5) * info.resolution
            
            dist_to_robot = math.hypot(wx - current_x, wy - current_y)
            
            # Check distance bounds first
            if dist_to_robot <= self.max_radius:
                if dist_to_robot >= self.hypothesis_min_dist:
                    cost = data[y, x]
                    # Then check cost
                    if cost < self.max_free_cost:
                        points.append((wx, wy, cost))
                    else:
                        discarded_costs.append(cost)
        
        # Fallback check if no points were found
        if not points:
            discarded_costs.clear() # Reset to track fallback discards instead
            for y, x in zip(y_idx, x_idx):
                wx = info.origin.position.x + (x + 0.5) * info.resolution
                wy = info.origin.position.y + (y + 0.5) * info.resolution
                
                dist_to_robot = math.hypot(wx - current_x, wy - current_y)
                
                if dist_to_robot <= self.max_radius:
                    if dist_to_robot >= self.hypothesis_fallback_min_dist:
                        cost = data[y, x]
                        if cost < self.max_free_cost:
                            points.append((wx, wy, cost))
                        else:
                            discarded_costs.append(cost)
        
        if not points:
            # 2. Log advanced debugging statistics if all points failed
            if discarded_costs:
                avg_cost = sum(discarded_costs) / len(discarded_costs)
                min_cost = min(discarded_costs)
                max_cost = max(discarded_costs)
                
                self.get_logger().warn(
                    f"Cannot generate hypothesis goal: No free space found. "
                    f"{len(discarded_costs)} points met distance criteria but failed cost check. "
                    f"Discarded Costs -> Min: {min_cost}, Max: {max_cost}, Avg: {avg_cost:.1f} (Threshold: {self.max_free_cost})", 
                    throttle_duration_sec=2.0
                )
            else:
                self.get_logger().warn("Cannot generate hypothesis goal: No valid mapped points found within distance bounds AT ALL.", throttle_duration_sec=2.0)
            return None
            
        region_points = []
        if self.target_region_center is not None:
            for pt in points:
                dist = math.hypot(pt[0] - self.target_region_center[0], pt[1] - self.target_region_center[1])
                if dist <= self.target_region_radius:
                    region_points.append(pt)
            if not region_points:
                self.get_logger().info("Target region has no valid points. Giving up on region.")
                self.target_region_center = None
                
        if self.target_region_center is None:
            anchor = random.choice(points)
            self.target_region_center = (anchor[0], anchor[1])
            self.get_logger().info(f"Selected NEW hypothesis target region at ({anchor[0]:.2f}, {anchor[1]:.2f})")
            for pt in points:
                dist = math.hypot(pt[0] - self.target_region_center[0], pt[1] - self.target_region_center[1])
                if dist <= self.target_region_radius:
                    region_points.append(pt)

        target = min(region_points, key=lambda p: p[2])
        self.get_logger().info(f"Selected hypothesis goal at ({target[0]:.2f}, {target[1]:.2f}) with occupancy cost: {int(target[2])}")
        
        goal = PoseStamped()
        goal.header.frame_id = self.global_frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(target[0])
        goal.pose.position.y = float(target[1])
        
        dx = goal.pose.position.x - current_x
        dy = goal.pose.position.y - current_y
        if dx == 0.0 and dy == 0.0:
            goal.pose.orientation.w = 1.0
            goal.pose.orientation.z = 0.0
        else:
            yaw = math.atan2(dy, dx)
            goal.pose.orientation.w = math.cos(yaw / 2.0)
            goal.pose.orientation.z = math.sin(yaw / 2.0)
            
        return goal

    def send_nav_goal(self, goal: PoseStamped):
        self.get_logger().info(f"Sending nav goal to ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})")
        if not self.nav_to_pose_client.server_is_ready():
            self.get_logger().error("Nav2 server not available")
            return
            
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = goal
        
        send_goal_future = self.nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.nav_goal_response_callback)
        self.goal_active = True

    def nav_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Goal rejected by server")
            self.goal_active = False
            return
        
        self.get_logger().info("Goal accepted by server")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_goal_result_callback)

    def nav_goal_result_callback(self, future):
        result = future.result()
        self.goal_active = False
        self.get_logger().info(f"Nav goal finished with status: {result.status}")
        
        if self.state == 'Return_To_Home' and result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Successfully returned home.")
            self._begin_completion()
        elif self.state == 'Return_To_Home':
            self.return_home_retries += 1
            if self.max_return_home_retries > 0 and self.return_home_retries >= self.max_return_home_retries:
                self.get_logger().error(
                    f"Failed to return home after {self.return_home_retries} attempts. "
                    "Proceeding to finalize and save map at current position."
                )
                self._begin_completion()
            else:
                self.get_logger().error("Failed to return home. Path might be blocked. Will retry shortly.")
                self.retry_home_time = self.get_clock().now().nanoseconds + int(2e9) # 2 seconds delay

    def _begin_completion(self):
        if should_save_survey_map(self.save_new_map, self.save_map_on_match, self.match_found):
            self.state = 'Saving_Map'
            settle_ns = int(max(0.0, float(self.pre_save_settle_delay)) * 1e9)
            self.save_ready_time = self.get_clock().now().nanoseconds + settle_ns
            self.get_logger().info(
                f"Transitioning to Saving_Map (settling for {self.pre_save_settle_delay:.1f}s before saving map bundle)."
            )
        else:
            self.map_save_status = "skipped_match_found" if self.match_found else "skipped_disabled"
            self.get_logger().info(
                f"Skipping map save ({self.map_save_status}). Writing summary and shutting down."
            )
            self.generate_summary()
            self.shutdown_requested = True

    def _run_map_save(self):
        try:
            script_path = resolve_save_script_path(self.save_map_script)
            if script_path is None:
                self.map_save_status = "failed_script_not_found"
                self.get_logger().error(
                    f"Cannot save survey map: save script not found (configured: '{self.save_map_script}')"
                )
                return

            runtime_root = resolve_runtime_root_from_db(
                self.map_database_dir,
                os.environ.get("FYP_RUNTIME_ROOT"),
            )
            indoor_maps_dir = runtime_root / "maps" / "indoor"
            indoor_maps_dir.mkdir(parents=True, exist_ok=True)
            map_name = build_unique_survey_map_name(self.map_name_prefix, indoor_maps_dir)
            bundle_dir = indoor_maps_dir / map_name
            self.saved_map_name = map_name
            self.saved_map_dir = str(bundle_dir)

            cmd = [
                "bash",
                str(script_path),
                map_name,
                "--runtime-root",
                str(runtime_root),
            ]
            self.get_logger().info(f"Saving survey map bundle '{map_name}' via: {' '.join(cmd)}")
            result = subprocess.run(
                cmd,
                check=False,
                timeout=float(self.save_map_timeout),
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            output = (result.stdout or "").strip()
            if output:
                for line in output.splitlines():
                    self.get_logger().info(f"[save_mapping_session] {line}")

            if result.returncode == 0:
                self.map_saved = True
                self.map_save_status = "success"
                self.get_logger().info(f"Map bundle saved and verified at {bundle_dir}")
            elif result.returncode == 3:
                self.map_saved = (bundle_dir / "manifest.yaml").is_file()
                self.map_save_status = "saved_consistency_warning"
                self.get_logger().warn(
                    f"Map files saved to {bundle_dir}, but consistency_ok=false "
                    "(check manifest.yaml / alignment_report.yaml)."
                )
            else:
                self.map_saved = False
                self.map_save_status = f"failed_rc_{result.returncode}"
                self.get_logger().error(
                    f"Map save script exited with code {result.returncode} for bundle {bundle_dir}"
                )
        except subprocess.TimeoutExpired:
            self.map_saved = False
            self.map_save_status = "failed_timeout"
            self.get_logger().error(
                f"Map save script timed out after {self.save_map_timeout:.1f}s"
            )
        except Exception as exc:
            self.map_saved = False
            self.map_save_status = "failed_exception"
            self.get_logger().error(f"Unexpected error while saving survey map: {exc}")
        finally:
            self.save_completed = True

    def generate_summary(self):
        log_dir = os.environ.get('FYP_LOG_SESSION_DIR', '/tmp')
        summary_file = os.path.join(log_dir, 'survey_summary.txt')
        with open(summary_file, 'w') as f:
            f.write("=== Survey Mode Summary ===\n")
            f.write(f"Date: {datetime.now().isoformat()}\n")
            f.write(f"Maps Database Dir: {self.map_database_dir}\n")
            f.write(f"Maps Tested: {', '.join(self.maps_tested)}\n")
            f.write(f"Distance Traveled: {self.distance_traveled:.2f} meters\n")
            f.write(f"Match Found: {self.match_found}\n")
            f.write(f"Matched Map Name: {self.matched_map_name}\n")
            f.write(f"Map Saved: {self.map_saved}\n")
            f.write(f"Map Save Status: {self.map_save_status}\n")
            f.write(f"Saved Map Name: {self.saved_map_name}\n")
            f.write(f"Saved Map Path: {self.saved_map_dir}\n")
            f.write("===========================\n")
        self.get_logger().info(f"Summary written to {summary_file}")

    def update_distance(self, current_x, current_y):
        if self.last_x is not None and self.last_y is not None:
            self.distance_traveled += math.hypot(current_x - self.last_x, current_y - self.last_y)
        self.last_x = current_x
        self.last_y = current_y

    def trigger_map_evaluation(self):
        if not self.untested_maps or self.waiting_for_service:
            return

        # Wait for a valid pose to ensure pointclouds are flowing and the localizer has data
        current_x, current_y = self.get_current_pose()
        if current_x is None:
            self.get_logger().info("Waiting for valid pose before evaluating maps...", throttle_duration_sec=2.0)
            return

        self.currently_testing_map = self.untested_maps.pop(0)
        if self.currently_testing_map not in self.maps_tested:
            self.maps_tested.append(self.currently_testing_map)
            
        descriptor_path = os.path.join(self.map_database_dir, self.currently_testing_map, 'localization', 'descriptor_index', 'scan_context.yaml')
        
        if not self.localizer_client.service_is_ready():
            self.get_logger().warn("GlobalRelocalize service not available")
            self.untested_maps.insert(0, self.currently_testing_map) # retry later
            return

        req = GlobalRelocalize.Request()
        req.descriptor_index = descriptor_path
        req.region = ''
        req.max_candidates = self.max_candidates
        
        self.get_logger().info(f"Evaluating map: {self.currently_testing_map}")
        future = self.localizer_client.call_async(req)
        future.add_done_callback(self.service_response_callback)
        self.waiting_for_service = True

    def service_response_callback(self, future):
        self.waiting_for_service = False
        try:
            response = future.result()
            score = response.best_score
            self.get_logger().info(f"Service returned score {score:.2f} for map {self.currently_testing_map}")
            self.handle_map_score(score)
        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")

    def handle_map_score(self, score):
        confidence = 0.0 if score == float('inf') else max(0.0, 1.0 - score)
        self.get_logger().info(f"Converted distance score {score:.2f} to confidence {confidence:.2f}")

        if self.state == 'Autonomous_Exploration':
            if confidence >= self.confidence_guess:
                self.get_logger().info(f"Match confidence {confidence:.2f} >= guess threshold. Transitioning to Hypothesis_Testing")
                self.state = 'Hypothesis_Testing'
                current_x, current_y = self.get_current_pose()
                self.hypothesis_start_x = current_x
                self.hypothesis_start_y = current_y
                self.matched_map_name = self.currently_testing_map
                if current_x is not None:
                    self.publish_marker(self.initial_guess_pub, Marker.SPHERE, 1.0, 1.0, 0.0, current_x, current_y)
        elif self.state == 'Hypothesis_Testing':
            if confidence >= self.confidence_confirm:
                current_x, current_y = self.get_current_pose()
                distance_moved = 0.0
                if self.hypothesis_start_x is not None and current_x is not None:
                    distance_moved = math.hypot(current_x - self.hypothesis_start_x, current_y - self.hypothesis_start_y)
                
                if distance_moved >= self.min_confirm_distance:
                    self.get_logger().info(f"Moved {distance_moved:.2f}m. Localization confirmed! Transitioning to Return_To_Home")
                    self.state = 'Return_To_Home'
                    self.goal_active = False
                    self.match_found = True
                    if current_x is not None:
                        self.publish_marker(self.confirmed_match_pub, Marker.SPHERE, 0.0, 1.0, 0.0, current_x, current_y)
                else:
                    self.get_logger().info(f"Match score high but moved only {distance_moved:.2f}m (< {self.min_confirm_distance}m). Waiting to move further.")
                    if not self.goal_active:
                        goal = self.get_real_hypothesis_goal()
                        if goal:
                            self.send_nav_goal(goal)
                        else:
                            self.get_logger().warn("Costmap received, but NO valid frontiers found! Check grid bounds and unknown space.", throttle_duration_sec=2.0)

            elif confidence < self.confidence_guess:
                self.get_logger().info("False positive match. Transitioning back to Autonomous_Exploration")
                self.state = 'Autonomous_Exploration'
                self.matched_map_name = "None"
            else:
                if not self.goal_active:
                    goal = self.get_real_hypothesis_goal()
                    if goal:
                        self.send_nav_goal(goal)
                    else:
                        self.get_logger().warn("Costmap received, but NO valid frontiers found! Check grid bounds and unknown space.", throttle_duration_sec=2.0)


    def state_machine_loop(self):
        if self.shutdown_requested:
            raise SystemExit(0)

        current_x, current_y = self.get_current_pose()
        if current_x is not None and current_y is not None:
            self.update_distance(current_x, current_y)
            
            if self.target_region_center is not None:
                dist_to_region = math.hypot(current_x - self.target_region_center[0], current_y - self.target_region_center[1])
                if dist_to_region < self.target_region_radius:
                    self.get_logger().info("Entered target region. Clearing region.")
                    self.target_region_center = None

        if self.state == 'Autonomous_Exploration':
            if not self.maps_tested and not self.untested_maps:
                self.get_logger().info("No maps found in database. Transitioning directly to Pure_Mapping")
                self.state = 'Pure_Mapping'
                self.goal_active = False
                return

            if not self.waiting_for_service and self.untested_maps:
                self.trigger_map_evaluation()
            
            if self.active_map_area >= self.threshold_x:
                self.get_logger().info(f"Map area {self.active_map_area} >= threshold. Transitioning to Pure_Mapping")
                self.state = 'Pure_Mapping'
                self.goal_active = False
            elif not self.goal_active:
                if self.occupancy_grid is None:
                    self.get_logger().info("Waiting for /global_costmap/costmap topic to be published...")
                    return
                goal = self.get_real_frontier_goal()
                if goal:
                    self.send_nav_goal(goal)
                else:
                    self.get_logger().warn("Costmap received, but NO valid frontiers found! Check grid bounds and unknown space.", throttle_duration_sec=2.0)

                    
        elif self.state == 'Hypothesis_Testing':
            if not self.waiting_for_service:
                self.untested_maps.insert(0, self.matched_map_name) # re-test the same map
                self.trigger_map_evaluation()
                    
        elif self.state == 'Pure_Mapping':
            if not self.goal_active:
                if self.occupancy_grid is None:
                    self.get_logger().info("Waiting for /map topic to be published...")
                    return
                goal = self.get_real_frontier_goal()
                if goal:
                    self.send_nav_goal(goal)
                else:
                    self.get_logger().info("Fully mapped within radius (no frontiers). Transitioning to Return_To_Home")
                    self.state = 'Return_To_Home'
                    
        elif self.state == 'Return_To_Home':
            if not self.goal_active:
                if hasattr(self, 'retry_home_time'):
                    if self.get_clock().now().nanoseconds < self.retry_home_time:
                        return
                    self.get_logger().info("Retrying to return home now...")
                    del self.retry_home_time

                goal = PoseStamped()
                goal.header.frame_id = self.global_frame_id
                goal.pose.position.x = 0.0
                goal.pose.position.y = 0.0
                goal.pose.orientation.w = 1.0
                self.send_nav_goal(goal)

        elif self.state == 'Saving_Map':
            if self.save_completed:
                self.generate_summary()
                self.get_logger().info("Survey complete. Shutting down system.")
                self.shutdown_requested = True
                raise SystemExit(0)
            if not self.save_in_progress:
                if self.save_ready_time is not None and self.get_clock().now().nanoseconds < self.save_ready_time:
                    return
                self.save_in_progress = True
                self.save_thread = threading.Thread(target=self._run_map_save, daemon=False)
                self.save_thread.start()

def main(args=None):
    rclpy.init(args=args)
    node = SurveyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node.save_thread is not None and node.save_thread.is_alive():
            node.save_thread.join(timeout=5.0)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
