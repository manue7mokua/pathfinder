import heapq
import math
import struct
import time
from dataclasses import dataclass
from threading import Lock
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

try:
    import tf2_ros
    from geometry_msgs.msg import TransformStamped
except Exception:  # pragma: no cover
    tf2_ros = None
    TransformStamped = None

import ArducamDepthCamera as ac


@dataclass(frozen=True)
class GridSpec:
    resolution_m: float = 0.05
    width: int = 100
    height: int = 100
    inflate_cells: int = 2

    @property
    def size_m(self) -> Tuple[float, float]:
        return (self.width * self.resolution_m, self.height * self.resolution_m)

    @property
    def origin_xy(self) -> Tuple[float, float]:
        sx, sy = self.size_m
        return (-sx / 2.0, -sy / 2.0)

    @property
    def center_cell(self) -> Tuple[int, int]:
        return (self.width // 2, self.height // 2)


class ToFPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("tof_planner_node")

        self.declare_parameter("frame_id", "map")
        self.declare_parameter("camera_height_m", 0.5)
        self.declare_parameter("max_distance_mm", 4000)
        self.declare_parameter("confidence_threshold", 30)

        # Planner: start near the "camera" edge of the local grid (low Y), goal toward +Y.
        # start_cell_x == -1 -> grid center column; start_cell_y is the row index (0 = min-Y edge).
        self.declare_parameter("planner.start_cell_x", -1)
        self.declare_parameter("planner.start_cell_y", 0)
        # If true, goal row = start_row + floor(max_range_m / resolution), clamped to grid.
        # If false, goal row = start_row + planner.goal_offset_cells (legacy behavior).
        self.declare_parameter("planner.goal_use_max_range", True)
        self.declare_parameter("planner.goal_offset_cells", 40)

        self.frame_id = str(self.get_parameter("frame_id").value)
        self.camera_height_m = float(self.get_parameter("camera_height_m").value)
        self.max_distance_mm = int(self.get_parameter("max_distance_mm").value)
        self.confidence_threshold = int(self.get_parameter("confidence_threshold").value)

        self.grid_spec = GridSpec()

        self.map_pub = self.create_publisher(OccupancyGrid, "/map", 10)
        self.points_pub = self.create_publisher(PointCloud2, "/depth/points", 10)
        self.path_pub = self.create_publisher(Path, "/ugv/path", 10)
        self.markers_pub = self.create_publisher(MarkerArray, "/debug/markers", 10)

        self._lock = Lock()
        self._cam: Optional[ac.ArducamCamera] = None
        self._last_cam_attempt_s: float = 0.0
        self._fx: Optional[float] = None
        self._fy: Optional[float] = None
        self._width: Optional[int] = None
        self._height: Optional[int] = None

        self._latest_points_xyz: Optional[np.ndarray] = None  # Nx3 float32 (meters)
        self._latest_occupied: Optional[np.ndarray] = None  # (H,W) bool

        self._setup_static_tf()

        self.create_timer(0.1, self._camera_poll_cb)  # ~10 Hz
        self.create_timer(1.0, self._map_publish_cb)  # 1 Hz

        self.get_logger().info("tof_planner_node started.")

    def _planner_start_cell(self) -> Tuple[int, int]:
        gs = self.grid_spec
        sx = int(self.get_parameter("planner.start_cell_x").value)
        sy = int(self.get_parameter("planner.start_cell_y").value)
        if sx < 0:
            sx = gs.center_cell[0]
        sx = max(0, min(gs.width - 1, sx))
        sy = max(0, min(gs.height - 1, sy))
        return (sx, sy)

    def _planner_goal_cell(self, start: Tuple[int, int]) -> Tuple[int, int]:
        gs = self.grid_spec
        sx, sy = start
        use_range = bool(self.get_parameter("planner.goal_use_max_range").value)
        if use_range:
            max_range_m = self.max_distance_mm / 1000.0
            dy = int(max_range_m / gs.resolution_m)
        else:
            dy = int(self.get_parameter("planner.goal_offset_cells").value)
        gy = sy + dy
        gy = max(0, min(gs.height - 1, gy))
        return (sx, gy)

    def _setup_static_tf(self) -> None:
        if tf2_ros is None or TransformStamped is None:
            return
        try:
            self._static_tf = tf2_ros.StaticTransformBroadcaster(self)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.frame_id
            t.child_frame_id = self.frame_id
            t.transform.translation.x = 0.0
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.0
            t.transform.rotation.w = 1.0
            self._static_tf.sendTransform(t)
        except Exception as e:
            self.get_logger().warn(f"Static TF publish failed: {e}")

    def _ensure_camera(self) -> bool:
        now_s = time.time()
        if self._cam is not None:
            return True

        if now_s - self._last_cam_attempt_s < 5.0:
            return False
        self._last_cam_attempt_s = now_s

        self.get_logger().info("Attempting ToF camera connect...")
        cam = ac.ArducamCamera()
        ret = cam.open(ac.Connection.CSI, 0)
        if ret != 0:
            self.get_logger().error(f"Failed to open camera. Error code: {ret}")
            try:
                cam.close()
            except Exception:
                pass
            return False

        ret = cam.start(ac.FrameType.DEPTH)
        if ret != 0:
            self.get_logger().error(f"Failed to start camera. Error code: {ret}")
            try:
                cam.close()
            except Exception:
                pass
            return False

        try:
            cam.setControl(ac.Control.RANGE, self.max_distance_mm)
        except Exception:
            pass

        try:
            info = cam.getCameraInfo()
            width = int(info.width)
            height = int(info.height)
        except Exception as e:
            self.get_logger().error(f"Failed to query camera info: {e}")
            cam.stop()
            cam.close()
            return False

        fx = None
        fy = None
        try:
            fx = cam.getControl(ac.Control.INTRINSIC_FX) / 100.0
            fy = cam.getControl(ac.Control.INTRINSIC_FY) / 100.0
        except Exception:
            pass

        if fx is None or fy is None or fx <= 0.0 or fy <= 0.0:
            # Fallback to FOV-based approximation (87.6 deg) from project requirement
            fov_rad = math.radians(87.6)
            fx = (width / 2.0) / math.tan(fov_rad / 2.0)
            fy = fx

        with self._lock:
            self._cam = cam
            self._width = width
            self._height = height
            self._fx = float(fx)
            self._fy = float(fy)

        self.get_logger().info(
            f"ToF camera connected: {width}x{height}, fx={fx:.2f}, fy={fy:.2f}"
        )
        return True

    def _drop_camera(self) -> None:
        with self._lock:
            cam = self._cam
            self._cam = None
            self._fx = None
            self._fy = None
            self._width = None
            self._height = None
            self._latest_points_xyz = None
            self._latest_occupied = None

        if cam is None:
            return
        try:
            cam.stop()
        except Exception:
            pass
        try:
            cam.close()
        except Exception:
            pass

    def _camera_poll_cb(self) -> None:
        if not self._ensure_camera():
            return

        with self._lock:
            cam = self._cam
            width = self._width
            height = self._height
            fx = self._fx
            fy = self._fy

        if cam is None or width is None or height is None or fx is None or fy is None:
            return

        try:
            frame = cam.requestFrame(200)
        except Exception as e:
            self.get_logger().error(f"Camera requestFrame failed: {e}")
            self._drop_camera()
            return

        if frame is None or not isinstance(frame, ac.DepthData):
            return

        try:
            depth_mm = np.asarray(frame.depth_data, dtype=np.float32)
            conf = np.asarray(frame.confidence_data, dtype=np.uint8)
        except Exception as e:
            self.get_logger().error(f"Camera frame decode failed: {e}")
            try:
                cam.releaseFrame(frame)
            except Exception:
                pass
            return

        try:
            cam.releaseFrame(frame)
        except Exception:
            pass

        if depth_mm.shape[0] != height or depth_mm.shape[1] != width:
            # Keep robust if SDK returns unexpected dimensions.
            height, width = depth_mm.shape[:2]

        depth_mm = depth_mm.copy()
        depth_mm[conf < self.confidence_threshold] = 0.0

        z_m = depth_mm / 1000.0  # distance down from camera in meters
        z_m[z_m <= 0.0] = np.nan

        u = np.arange(width, dtype=np.float32)
        v = np.arange(height, dtype=np.float32)
        uu, vv = np.meshgrid(u, v)

        x = (uu - (width / 2.0)) * z_m / fx
        y = (vv - (height / 2.0)) * z_m / fy
        height_above_ground = self.camera_height_m - z_m

        valid = ~np.isnan(z_m)
        occ = valid & (height_above_ground >= 0.05) & (height_above_ground <= 1.5)

        points = np.stack((x, y, height_above_ground), axis=-1)  # meters
        pts = points[valid].astype(np.float32, copy=False)

        # Build occupancy mask in grid coords (centered at robot/map origin).
        gs = self.grid_spec
        occ_grid = np.zeros((gs.height, gs.width), dtype=bool)
        if np.any(occ):
            occ_pts = points[occ]
            gx = (occ_pts[:, 0] / gs.resolution_m).astype(np.int32) + gs.center_cell[0]
            gy = (occ_pts[:, 1] / gs.resolution_m).astype(np.int32) + gs.center_cell[1]
            m = (gx >= 0) & (gx < gs.width) & (gy >= 0) & (gy < gs.height)
            gx = gx[m]
            gy = gy[m]
            occ_grid[gy, gx] = True

        occ_grid = self._inflate(occ_grid, gs.inflate_cells)

        with self._lock:
            self._latest_points_xyz = pts
            self._latest_occupied = occ_grid

    def _inflate(self, occ: np.ndarray, r: int) -> np.ndarray:
        if r <= 0:
            return occ
        h, w = occ.shape
        out = occ.copy()
        ys, xs = np.where(occ)
        if ys.size == 0:
            return out
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                y2 = ys + dy
                x2 = xs + dx
                m = (y2 >= 0) & (y2 < h) & (x2 >= 0) & (x2 < w)
                out[y2[m], x2[m]] = True
        return out

    def _map_publish_cb(self) -> None:
        with self._lock:
            occ = None if self._latest_occupied is None else self._latest_occupied.copy()
            pts = None if self._latest_points_xyz is None else self._latest_points_xyz.copy()

        if occ is None:
            return

        self._publish_occupancy_grid(occ)
        if pts is not None:
            self._publish_pointcloud(pts)

        start = self._planner_start_cell()
        goal = self._planner_goal_cell(start)
        path_cells = self._a_star(occ, start, goal)
        self._publish_path_and_markers(path_cells, start, goal)

    def _publish_occupancy_grid(self, occ: np.ndarray) -> None:
        gs = self.grid_spec
        msg = OccupancyGrid()
        msg.header = Header()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.info.resolution = float(gs.resolution_m)
        msg.info.width = int(gs.width)
        msg.info.height = int(gs.height)
        ox, oy = gs.origin_xy
        msg.info.origin = Pose()
        msg.info.origin.position.x = float(ox)
        msg.info.origin.position.y = float(oy)
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

        data = np.zeros((gs.height, gs.width), dtype=np.int8)
        data[occ] = 100
        msg.data = data.flatten(order="C").tolist()
        self.map_pub.publish(msg)

    def _publish_pointcloud(self, points_xyz: np.ndarray) -> None:
        header = Header()
        header.frame_id = self.frame_id
        header.stamp = self.get_clock().now().to_msg()

        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = int(points_xyz.shape[0])
        msg.is_dense = True
        msg.is_bigendian = False
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width

        buf = bytearray(msg.row_step)
        for i, (x, y, z) in enumerate(points_xyz):
            struct.pack_into("<fff", buf, i * 12, float(x), float(y), float(z))
        msg.data = bytes(buf)
        self.points_pub.publish(msg)

    def _a_star(
        self, occ: np.ndarray, start: Tuple[int, int], goal: Tuple[int, int]
    ) -> List[Tuple[int, int]]:
        h, w = occ.shape
        sx, sy = start
        gx, gy = goal
        if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
            self.get_logger().warn("Start/goal out of bounds; publishing empty path.")
            return []
        if occ[sy, sx] or occ[gy, gx]:
            self.get_logger().warn("Start/goal occupied; publishing empty path.")
            return []

        gscore = np.full((h, w), np.inf, dtype=np.float32)
        gscore[sy, sx] = 0.0
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}

        def heuristic(ax: int, ay: int) -> float:
            return math.hypot(gx - ax, gy - ay)

        open_heap: List[Tuple[float, int, int]] = []
        heapq.heappush(open_heap, (heuristic(sx, sy), sx, sy))

        neighbors = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (1, 1, math.sqrt(2.0)),
        ]

        closed = np.zeros((h, w), dtype=bool)

        while open_heap:
            _, x, y = heapq.heappop(open_heap)
            if closed[y, x]:
                continue
            closed[y, x] = True

            if (x, y) == (gx, gy):
                return self._reconstruct_path(came_from, (gx, gy), (sx, sy))

            for dx, dy, step_cost in neighbors:
                nx = x + dx
                ny = y + dy
                if nx < 0 or nx >= w or ny < 0 or ny >= h:
                    continue
                if occ[ny, nx] or closed[ny, nx]:
                    continue
                ng = float(gscore[y, x] + step_cost)
                if ng < float(gscore[ny, nx]):
                    gscore[ny, nx] = ng
                    came_from[(nx, ny)] = (x, y)
                    f = ng + heuristic(nx, ny)
                    heapq.heappush(open_heap, (f, nx, ny))

        self.get_logger().warn("No path found; publishing empty path.")
        return []

    def _reconstruct_path(
        self,
        came_from: Dict[Tuple[int, int], Tuple[int, int]],
        end: Tuple[int, int],
        start: Tuple[int, int],
    ) -> List[Tuple[int, int]]:
        path = [end]
        cur = end
        while cur != start:
            cur = came_from.get(cur)
            if cur is None:
                return []
            path.append(cur)
        path.reverse()
        return path

    def _cell_to_xy(self, cell: Tuple[int, int]) -> Tuple[float, float]:
        gs = self.grid_spec
        ox, oy = gs.origin_xy
        cx, cy = cell
        x = ox + (cx + 0.5) * gs.resolution_m
        y = oy + (cy + 0.5) * gs.resolution_m
        return (x, y)

    def _publish_path_and_markers(
        self,
        path_cells: List[Tuple[int, int]],
        start: Tuple[int, int],
        goal: Tuple[int, int],
    ) -> None:
        now = self.get_clock().now().to_msg()

        path_msg = Path()
        path_msg.header.frame_id = self.frame_id
        path_msg.header.stamp = now
        poses: List[PoseStamped] = []
        for c in path_cells:
            x, y = self._cell_to_xy(c)
            ps = PoseStamped()
            ps.header.frame_id = self.frame_id
            ps.header.stamp = now
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0
            poses.append(ps)
        path_msg.poses = poses
        self.path_pub.publish(path_msg)

        markers = MarkerArray()

        def sphere(marker_id: int, xy: Tuple[float, float], rgba: Tuple[float, float, float, float]) -> Marker:
            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = now
            m.ns = "debug"
            m.id = marker_id
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(xy[0])
            m.pose.position.y = float(xy[1])
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = 0.2
            m.scale.y = 0.2
            m.scale.z = 0.2
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        start_xy = self._cell_to_xy(start)
        goal_xy = self._cell_to_xy(goal)
        markers.markers.append(sphere(0, start_xy, (0.0, 1.0, 0.0, 0.9)))
        markers.markers.append(sphere(1, goal_xy, (1.0, 0.0, 0.0, 0.9)))

        line = Marker()
        line.header.frame_id = self.frame_id
        line.header.stamp = now
        line.ns = "debug"
        line.id = 2
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.05
        line.color.r = 1.0
        line.color.g = 1.0
        line.color.b = 0.0
        line.color.a = 0.9
        pts: List[Point] = []
        for c in path_cells:
            x, y = self._cell_to_xy(c)
            p = Point()
            p.x = float(x)
            p.y = float(y)
            p.z = 0.05
            pts.append(p)
        line.points = pts
        markers.markers.append(line)

        self.markers_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ToFPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

