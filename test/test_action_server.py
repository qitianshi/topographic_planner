"""ROS 2 integration tests for TopographicPlannerNode (lifecycle, TF, QoS, action)."""

from __future__ import annotations

import math
import os
import time
from typing import Callable
import unittest

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import (
    Point,
    Pose,
    PoseStamped,
    Quaternion,
    TransformStamped,
)
from grid_map_msgs.msg import GridMap, GridMapInfo
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing
import launch_testing.actions
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path as NavPath
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, Header, MultiArrayDimension
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray


def _quat_from_yaw(yaw: float) -> Quaternion:
    return Quaternion(
        x=0.0, y=0.0, z=math.sin(0.5 * yaw), w=math.cos(0.5 * yaw)
    )


def _yaw_from_quat(q: Quaternion) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def _make_pose(
    frame_id: str, x: float, y: float, z: float = 0.0, yaw: float = 0.0
) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    pose.pose.orientation = _quat_from_yaw(yaw)
    return pose


def _make_grid_map(
    rows: int,
    cols: int,
    resolution: float,
    frame_id: str = "map",
    layers: list[str] | None = None,
    elev_fn: Callable[[float, float], float] = lambda _x, _y: 0.0,
    trav_fn: Callable[[float, float], float] = lambda _x, _y: 0.0,
) -> GridMap:
    layer_names = layers if layers is not None else ["elevation", "traversability"]
    length_x = rows * resolution
    length_y = cols * resolution
    x_top = 0.5 * length_x
    y_top = 0.5 * length_y

    def pack(fn: Callable[[float, float], float]) -> Float32MultiArray:
        arr = Float32MultiArray()
        arr.layout.dim = [
            MultiArrayDimension(label="column_index", size=cols, stride=rows * cols),
            MultiArrayDimension(label="row_index", size=rows, stride=rows),
        ]
        arr.layout.data_offset = 0
        arr.data = [
            float(fn(x_top - (r + 0.5) * resolution, y_top - (c + 0.5) * resolution))
            for c in range(cols)
            for r in range(rows)
        ]
        return arr

    layer_fns: dict[str, Callable[[float, float], float]] = {
        "elevation": elev_fn,
        "traversability": trav_fn,
    }
    msg = GridMap()
    msg.header = Header(frame_id=frame_id)
    msg.info = GridMapInfo(
        resolution=resolution,
        length_x=length_x,
        length_y=length_y,
        pose=Pose(
            position=Point(x=0.0, y=0.0, z=0.0),
            orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
    )
    msg.layers = layer_names
    msg.basic_layers = layer_names
    msg.data = [pack(layer_fns.get(name, lambda _x, _y: 0.0)) for name in layer_names]
    msg.outer_start_index = 0
    msg.inner_start_index = 0
    return msg


def _make_static_tf(
    parent: str,
    child: str,
    tx: float,
    ty: float,
    tz: float = 0.0,
    yaw: float = 0.0,
) -> TransformStamped:
    tf_msg = TransformStamped()
    tf_msg.header.frame_id = parent
    tf_msg.child_frame_id = child
    tf_msg.transform.translation.x = tx
    tf_msg.transform.translation.y = ty
    tf_msg.transform.translation.z = tz
    tf_msg.transform.rotation = _quat_from_yaw(yaw)
    return tf_msg


@pytest.mark.launch_test
def generate_test_description() -> LaunchDescription:
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")

    # Main node under test (starts unconfigured so we can exercise our lifecycle hooks)
    main_node = LifecycleNode(
        package="topographic_planner",
        executable="topographic_planner_node",
        name="topographic_planner_node",
        namespace="",
        output="screen",
        parameters=[
            {
                "robot_base_frame": "base_link",
                "publish_search_tree": False,
                "smoother.enabled": True,
            }
        ],
    )

    # Secondary namespaced instance for search_tree debug & slow-search cancel/preempt
    debug_node = LifecycleNode(
        package="topographic_planner",
        executable="topographic_planner_node",
        name="topographic_planner_node",
        namespace="debug_planner",
        output="screen",
        parameters=[
            {
                "publish_search_tree": True,
                "weight_heuristic": 0.0,  # Dijkstra for deterministic slow search
                "smoother.enabled": False,
            }
        ],
    )

    return LaunchDescription(
        [
            main_node,
            debug_node,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestActionServerIntegration(unittest.TestCase):
    """Tier 2 integration tests verifying TopographicPlannerNode's ROS/Nav2 contracts."""

    node: Node
    tf_broadcaster: tf2_ros.StaticTransformBroadcaster
    map_qos: QoSProfile

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("test_action_server_client")

        cls.map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # Publish latched static transforms used across TF tests:
        #   map -> odom: translated by (0.5, -0.5) and rotated +90 deg
        #   map -> base_link: robot sitting at (-0.8, 0.4) in map frame
        cls.tf_broadcaster = tf2_ros.StaticTransformBroadcaster(cls.node)
        cls.tf_broadcaster.sendTransform(
            [
                _make_static_tf("map", "odom", 0.5, -0.5, 0.0, math.pi / 2.0),
                _make_static_tf("map", "base_link", -0.8, 0.4, 0.0, 0.0),
            ]
        )

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin_for(self, duration_sec: float) -> None:
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _spin_until(
        self, predicate: Callable[[], bool], timeout_sec: float = 2.0
    ) -> bool:
        deadline = time.monotonic() + timeout_sec
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return predicate()

    def _wait_future(self, future: rclpy.Future, timeout_sec: float = 10.0) -> object:
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertTrue(future.done(), f"Timed out after {timeout_sec}s waiting for future")
        return future.result()

    def _change_state(self, node_fqn: str, transition_id: int) -> bool:
        cli = self.node.create_client(ChangeState, f"{node_fqn}/change_state")
        self.assertTrue(
            cli.wait_for_service(timeout_sec=10.0),
            f"{node_fqn}/change_state unavailable",
        )
        req = ChangeState.Request()
        req.transition.id = transition_id
        resp = self._wait_future(cli.call_async(req))
        self.node.destroy_client(cli)
        return bool(resp.success)

    def _get_state_id(self, node_fqn: str) -> int:
        cli = self.node.create_client(GetState, f"{node_fqn}/get_state")
        self.assertTrue(cli.wait_for_service(timeout_sec=10.0))
        resp = self._wait_future(cli.call_async(GetState.Request()))
        self.node.destroy_client(cli)
        return int(resp.current_state.id)

    def _ensure_active(self, node_fqn: str) -> None:
        state_id = self._get_state_id(node_fqn)
        if state_id == State.PRIMARY_STATE_UNCONFIGURED:
            self.assertTrue(
                self._change_state(node_fqn, Transition.TRANSITION_CONFIGURE)
            )
            state_id = State.PRIMARY_STATE_INACTIVE
        if state_id == State.PRIMARY_STATE_INACTIVE:
            self.assertTrue(
                self._change_state(node_fqn, Transition.TRANSITION_ACTIVATE)
            )

    def _send_goal_and_wait(
        self,
        action_name: str,
        start: PoseStamped,
        goal: PoseStamped,
        use_start: bool = True,
    ) -> tuple[bool, int | None, ComputePathToPose.Result | None]:
        client = ActionClient(self.node, ComputePathToPose, action_name)
        self.assertTrue(
            client.wait_for_server(timeout_sec=10.0),
            f"Action server {action_name} unavailable",
        )
        req = ComputePathToPose.Goal()
        req.use_start = use_start
        req.start = start
        req.goal = goal

        handle = self._wait_future(client.send_goal_async(req))
        if not handle.accepted:
            client.destroy()
            return False, None, None
        wrapped = self._wait_future(handle.get_result_async())
        client.destroy()
        return True, int(wrapped.status), wrapped.result

    def test_01_transient_local_latched_map_and_lifecycle_hooks(self) -> None:
        """Tests our lifecycle hooks (configure/activate/deactivate/cleanup) and
        transient_local latched map reception.

        Publishes a latched GridMap BEFORE configuring the node. Expects:
          - In inactive state, goals are rejected or aborted.
          - After activate, planning succeeds immediately using the latched map.
          - After deactivate, goals are rejected/aborted again.
          - After cleanup -> configure -> activate, cached_map_ was cleared so
            planning fails cleanly with UNKNOWN and non-empty error_msg.
        """
        node_fqn = "/topographic_planner_node"
        self.assertEqual(self._get_state_id(node_fqn), State.PRIMARY_STATE_UNCONFIGURED)

        # Publish latched map before the node even creates its subscription
        map_pub = self.node.create_publisher(GridMap, "/grid_map", self.map_qos)
        map_pub.publish(_make_grid_map(rows=30, cols=30, resolution=0.1))

        self.assertTrue(self._change_state(node_fqn, Transition.TRANSITION_CONFIGURE))
        time.sleep(0.2)

        # Inactive node must not succeed on planning goals
        accepted, status, _ = self._send_goal_and_wait(
            "/compute_path_to_pose",
            _make_pose("map", -1.0, 0.0),
            _make_pose("map", 1.0, 0.0),
        )
        self.assertTrue(
            (not accepted) or (status != GoalStatus.STATUS_SUCCEEDED),
            "Inactive planner should not succeed on goals",
        )

        # Activate -> latched map from before configure should be ready immediately
        self.assertTrue(self._change_state(node_fqn, Transition.TRANSITION_ACTIVATE))
        accepted, status, res = self._send_goal_and_wait(
            "/compute_path_to_pose",
            _make_pose("map", -1.0, 0.0),
            _make_pose("map", 1.0, 0.0),
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        assert res is not None
        self.assertGreater(len(res.path.poses), 2)

        # Deactivate -> stop serving goals
        self.assertTrue(self._change_state(node_fqn, Transition.TRANSITION_DEACTIVATE))
        accepted, status, _ = self._send_goal_and_wait(
            "/compute_path_to_pose",
            _make_pose("map", -1.0, 0.0),
            _make_pose("map", 1.0, 0.0),
        )
        self.assertTrue(
            (not accepted) or (status != GoalStatus.STATUS_SUCCEEDED),
            "Deactivated planner should not succeed on goals",
        )

        # Destroy publisher before cleanup so reconfigure doesn't re-receive a latched map
        self.node.destroy_publisher(map_pub)
        time.sleep(0.1)

        # Cleanup clears cached_map_; after re-configure + activate, no-map error must fire
        self.assertTrue(self._change_state(node_fqn, Transition.TRANSITION_CLEANUP))
        self.assertTrue(self._change_state(node_fqn, Transition.TRANSITION_CONFIGURE))
        self.assertTrue(self._change_state(node_fqn, Transition.TRANSITION_ACTIVATE))

        accepted, status, res = self._send_goal_and_wait(
            "/compute_path_to_pose",
            _make_pose("map", -1.0, 0.0),
            _make_pose("map", 1.0, 0.0),
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        assert res is not None
        self.assertEqual(res.error_code, ComputePathToPose.Result.UNKNOWN)
        self.assertTrue(len(res.error_msg) > 0)
        self.assertEqual(len(res.path.poses), 0)

    def test_02_tf_rotated_frame_z_elevation_orientation_plan_and_timing(self) -> None:
        """Tests use_start=true across a rotated TF frame, 3D elevation Z
        draping, transformed goal orientation, /plan publishing, and
        planning_time reporting.

        Publishes a tilted plane z = 1.0 + 0.2*x - 0.1*y, sends start/goal in
        the rotated 'odom' frame, and expects:
          - result.path and /plan in 'map' frame with matching poses
          - pose.position.z matching the tilted elevation surface
          - final waypoint yaw matching goal yaw rotated from 'odom' into 'map'
          - planning_time > 0
        """
        self._ensure_active("/topographic_planner_node")

        def tilted_elev(x: float, y: float) -> float:
            return 1.0 + 0.2 * x - 0.1 * y

        plans_received: list[NavPath] = []
        plan_sub = self.node.create_subscription(
            NavPath, "/plan", lambda msg: plans_received.append(msg), 10
        )
        map_pub = self.node.create_publisher(GridMap, "/grid_map", self.map_qos)
        map_pub.publish(
            _make_grid_map(rows=40, cols=40, resolution=0.1, elev_fn=tilted_elev)
        )
        time.sleep(0.25)

        # map -> odom is T=(0.5, -0.5), yaw=+90 deg:
        #   p_map = (0.5 - y_odom, -0.5 + x_odom)
        # Choose odom points mapping cleanly inside [-2, 2]^2:
        #   start_odom = (0.0, 1.5) -> start_map = (-1.0, -0.5)
        #   goal_odom  = (1.5, -0.5) -> goal_map = (1.0, 1.0), yaw_odom=0 -> yaw_map=+pi/2
        accepted, status, res = self._send_goal_and_wait(
            "/compute_path_to_pose",
            _make_pose("odom", 0.0, 1.5, yaw=0.0),
            _make_pose("odom", 1.5, -0.5, yaw=0.0),
            use_start=True,
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        assert res is not None
        self.assertEqual(res.error_code, ComputePathToPose.Result.NONE)
        self.assertEqual(res.path.header.frame_id, "map")
        self.assertGreater(len(res.path.poses), 5)

        # Check start/goal transformed coordinates and Z draping
        first = res.path.poses[0].pose.position
        last = res.path.poses[-1].pose.position
        self.assertAlmostEqual(first.x, -1.0, delta=0.12)
        self.assertAlmostEqual(first.y, -0.5, delta=0.12)
        self.assertAlmostEqual(last.x, 1.0, delta=0.12)
        self.assertAlmostEqual(last.y, 1.0, delta=0.12)

        for ps in res.path.poses:
            self.assertEqual(ps.header.frame_id, "map")
            expected_z = tilted_elev(ps.pose.position.x, ps.pose.position.y)
            self.assertAlmostEqual(ps.pose.position.z, expected_z, delta=0.05)

        # Final orientation must be transformed into map frame (+pi/2)
        final_yaw = _yaw_from_quat(res.path.poses[-1].pose.orientation)
        self.assertAlmostEqual(final_yaw, math.pi / 2.0, delta=1e-2)

        # planning_time must be populated and positive
        plan_ns = res.planning_time.sec * 1_000_000_000 + res.planning_time.nanosec
        self.assertGreater(plan_ns, 0)

        # /plan topic must receive the published path
        self.assertTrue(self._spin_until(lambda: bool(plans_received), timeout_sec=2.0))
        self.assertEqual(len(plans_received), 1)
        self.assertEqual(len(plans_received[0].poses), len(res.path.poses))

        self.node.destroy_subscription(plan_sub)
        self.node.destroy_publisher(map_pub)

    def test_03_use_start_false_uses_robot_base_link_tf(self) -> None:
        """Tests goal.use_start == false (default Nav2 BT behavior).

        Sends an invalid/unrelated goal.start with use_start=false while
        map -> base_link is broadcast at (-0.8, 0.4). Expects the returned path
        to start at (-0.8, 0.4) in map frame.
        """
        self._ensure_active("/topographic_planner_node")
        map_pub = self.node.create_publisher(GridMap, "/grid_map", self.map_qos)
        map_pub.publish(_make_grid_map(rows=40, cols=40, resolution=0.1))
        time.sleep(0.25)

        # Populate goal.start with an invalid frame to verify it is ignored
        bogus_start = _make_pose("nonexistent_frame", 99.0, 99.0)
        accepted, status, res = self._send_goal_and_wait(
            "/compute_path_to_pose",
            bogus_start,
            _make_pose("map", 0.8, 0.4),
            use_start=False,
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        assert res is not None
        first = res.path.poses[0].pose.position
        self.assertAlmostEqual(first.x, -0.8, delta=0.12)
        self.assertAlmostEqual(first.y, 0.4, delta=0.12)

        self.node.destroy_publisher(map_pub)

    def test_04_dynamic_map_replacement_and_resized_bounds(self) -> None:
        """Tests live global-map updates: replacing the cached GridMap with a
        larger map containing a new obstacle barrier.

        Expects a plan on map A (3x3m clear) to go straight along y=0, and after
        publishing map B (5x5m with a lethal barrier at x=0, y<=1.0), expects a
        plan to a goal outside map A's old bounds (x=2.0) to succeed and detour
        around the new barrier (max y > 1.0).
        """
        self._ensure_active("/topographic_planner_node")
        map_pub = self.node.create_publisher(GridMap, "/grid_map", self.map_qos)

        # Map A: 3m x 3m clear
        map_pub.publish(_make_grid_map(rows=30, cols=30, resolution=0.1))
        time.sleep(0.25)

        accepted, status, res_a = self._send_goal_and_wait(
            "/compute_path_to_pose",
            _make_pose("map", -1.0, 0.0),
            _make_pose("map", 1.0, 0.0),
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        assert res_a is not None
        self.assertLess(
            max(abs(p.pose.position.y) for p in res_a.path.poses), 0.25
        )

        # Map B: expanded to 5m x 5m with a lethal barrier at x in [-0.15, 0.15], y <= 1.0
        def barrier_trav(x: float, y: float) -> float:
            if abs(x) <= 0.15 and y <= 1.0:
                return 254.0
            return 0.0

        map_pub.publish(
            _make_grid_map(rows=50, cols=50, resolution=0.1, trav_fn=barrier_trav)
        )
        time.sleep(0.25)

        # Goal at x=2.0 was outside Map A ([-1.5, 1.5]) but is inside Map B ([-2.5, 2.5])
        accepted, status, res_b = self._send_goal_and_wait(
            "/compute_path_to_pose",
            _make_pose("map", -2.0, 0.0),
            _make_pose("map", 2.0, 0.0),
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        assert res_b is not None
        self.assertGreater(
            max(p.pose.position.y for p in res_b.path.poses), 1.0
        )

        self.node.destroy_publisher(map_pub)

    def test_05_error_codes_messages_and_no_plan_published_on_failure(self) -> None:
        """Tests the full Nav2 ComputePathToPose error contract across failure
        modes: TF_ERROR, MissingLayer (UNKNOWN), START_OUTSIDE_MAP,
        GOAL_OUTSIDE_MAP, START_OCCUPIED, GOAL_OCCUPIED, and NO_VALID_PATH.

        Expects every failure to finish ABORTED with the exact Nav2 error_code,
        an empty path, a non-empty error_msg, and zero publishes on /plan.
        """
        self._ensure_active("/topographic_planner_node")

        plans_received: list[NavPath] = []
        plan_sub = self.node.create_subscription(
            NavPath, "/plan", lambda msg: plans_received.append(msg), 10
        )
        map_pub = self.node.create_publisher(GridMap, "/grid_map", self.map_qos)

        # 1. Missing traversability layer -> UNKNOWN
        map_pub.publish(
            _make_grid_map(rows=20, cols=20, resolution=0.1, layers=["elevation"])
        )
        time.sleep(0.25)
        with self.subTest(case="MISSING_LAYER"):
            accepted, status, res = self._send_goal_and_wait(
                "/compute_path_to_pose",
                _make_pose("map", -0.5, 0.0),
                _make_pose("map", 0.5, 0.0),
            )
            self.assertTrue(accepted)
            self.assertEqual(status, GoalStatus.STATUS_ABORTED)
            assert res is not None
            self.assertEqual(res.error_code, ComputePathToPose.Result.UNKNOWN)
            self.assertTrue(
                len(res.error_msg) > 0,
                "Expected non-empty error_msg for MissingLayer",
            )
            self.assertEqual(len(res.path.poses), 0)

        # Publish a 4m x 4m map with:
        #   - lethal spot at (-1.0, -1.0) for StartOccupied / GoalOccupied
        #   - interior lethal ring enclosing (0.0, 0.0) (away from map borders) for NoPath
        def error_map_trav(x: float, y: float) -> float:
            if math.hypot(x + 1.0, y + 1.0) <= 0.15:
                return 254.0
            d_ring = math.hypot(x, y)
            if 0.25 <= d_ring <= 0.45:
                return 254.0
            return 0.0

        map_pub.publish(
            _make_grid_map(rows=40, cols=40, resolution=0.1, trav_fn=error_map_trav)
        )
        time.sleep(0.25)

        cases: list[tuple[str, PoseStamped, PoseStamped, int]] = [
            (
                "TF_ERROR",
                _make_pose("unknown_frame", 0.0, 0.0),
                _make_pose("map", 1.0, 1.0),
                ComputePathToPose.Result.TF_ERROR,
            ),
            (
                "START_OUTSIDE_MAP",
                _make_pose("map", 5.0, 0.0),
                _make_pose("map", 1.0, 1.0),
                ComputePathToPose.Result.START_OUTSIDE_MAP,
            ),
            (
                "GOAL_OUTSIDE_MAP",
                _make_pose("map", 1.0, 1.0),
                _make_pose("map", -5.0, 0.0),
                ComputePathToPose.Result.GOAL_OUTSIDE_MAP,
            ),
            (
                "START_OCCUPIED",
                _make_pose("map", -1.0, -1.0),
                _make_pose("map", 1.0, 1.0),
                ComputePathToPose.Result.START_OCCUPIED,
            ),
            (
                "GOAL_OCCUPIED",
                _make_pose("map", 1.0, 1.0),
                _make_pose("map", -1.0, -1.0),
                ComputePathToPose.Result.GOAL_OCCUPIED,
            ),
            (
                "NO_VALID_PATH",
                _make_pose("map", 0.0, 0.0),  # enclosed in interior lethal ring
                _make_pose("map", 1.0, 1.0),
                ComputePathToPose.Result.NO_VALID_PATH,
            ),
        ]

        for label, start_p, goal_p, expected_code in cases:
            with self.subTest(case=label):
                accepted, status, res = self._send_goal_and_wait(
                    "/compute_path_to_pose", start_p, goal_p
                )
                self.assertTrue(accepted)
                self.assertEqual(status, GoalStatus.STATUS_ABORTED)
                assert res is not None
                self.assertEqual(res.error_code, expected_code)
                self.assertEqual(len(res.path.poses), 0)
                self.assertTrue(
                    len(res.error_msg) > 0,
                    f"Expected non-empty error_msg for {label}",
                )

        self._spin_for(0.2)
        self.assertEqual(
            len(plans_received), 0, "Failed plans must not publish on /plan"
        )

        self.node.destroy_subscription(plan_sub)
        self.node.destroy_publisher(map_pub)

    def test_06_debug_search_tree_batched_on_success_failure_and_empty(self) -> None:
        """Tests publish_search_tree=true on the /debug_planner instance.

        Expects exactly one batched LINE_LIST MarkerArray (with Z sampled from
        elevation) on FoundPath, one batched LINE_LIST MarkerArray on NoPath
        (for debugging failed searches), and a DELETE marker when start == goal.
        """
        debug_fqn = "/debug_planner/topographic_planner_node"
        self._ensure_active(debug_fqn)

        markers_received: list[MarkerArray] = []
        tree_sub = self.node.create_subscription(
            MarkerArray,
            "/debug_planner/search_tree",
            lambda msg: markers_received.append(msg),
            10,
        )

        def map_trav(x: float, y: float) -> float:
            d = math.hypot(x, y)
            return 254.0 if 0.25 <= d <= 0.45 else 0.0

        map_pub = self.node.create_publisher(
            GridMap, "/debug_planner/grid_map", self.map_qos
        )
        map_pub.publish(
            _make_grid_map(
                rows=40,
                cols=40,
                resolution=0.1,
                elev_fn=lambda _x, _y: 1.75,
                trav_fn=map_trav,
            )
        )
        time.sleep(0.3)

        # 1. FoundPath -> 1 batched LINE_LIST with Z == 1.75
        markers_received.clear()
        accepted, status, _ = self._send_goal_and_wait(
            "/debug_planner/compute_path_to_pose",
            _make_pose("map", -0.6, -0.8),
            _make_pose("map", 0.6, -0.8),
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(
            self._spin_until(lambda: bool(markers_received), timeout_sec=2.0)
        )
        self._spin_for(0.1)
        self.assertEqual(len(markers_received), 1, "Expected 1 batched MarkerArray")
        m = markers_received[0].markers[0]
        self.assertEqual(m.type, Marker.LINE_LIST)
        self.assertEqual(m.action, Marker.ADD)
        self.assertGreater(len(m.points), 2)
        self.assertEqual(len(m.points) % 2, 0)
        self.assertAlmostEqual(m.points[0].z, 1.75, delta=1e-2)

        # 2. NoPath (start inside interior lethal ring) -> still publishes 1 batched LINE_LIST
        markers_received.clear()
        accepted, status, _ = self._send_goal_and_wait(
            "/debug_planner/compute_path_to_pose",
            _make_pose("map", 0.0, 0.0),
            _make_pose("map", 1.0, 1.0),
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertTrue(
            self._spin_until(lambda: bool(markers_received), timeout_sec=2.0)
        )
        self.assertEqual(len(markers_received), 1)
        self.assertEqual(markers_received[0].markers[0].action, Marker.ADD)
        self.assertGreater(len(markers_received[0].markers[0].points), 0)

        # 3. start == goal (0 edges) -> publishes DELETE to clear stale tree
        markers_received.clear()
        accepted, status, _ = self._send_goal_and_wait(
            "/debug_planner/compute_path_to_pose",
            _make_pose("map", 1.0, 1.0),
            _make_pose("map", 1.0, 1.0),
        )
        self.assertTrue(accepted)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(
            self._spin_until(lambda: bool(markers_received), timeout_sec=2.0)
        )
        self.assertEqual(len(markers_received), 1)
        self.assertEqual(markers_received[0].markers[0].action, Marker.DELETE)

        self.node.destroy_subscription(tree_sub)
        self.node.destroy_publisher(map_pub)

    def test_07_goal_cancellation_and_preemption(self) -> None:
        """Tests explicit goal cancellation and goal preemption on a large
        Dijkstra search (/debug_planner with weight_heuristic=0.0).

        Expects:
          - Cancelling an in-flight goal terminates it without SUCCEEDED.
          - Sending a second goal while the first is running preempts the first
            and succeeds on the newer goal.
        """
        debug_fqn = "/debug_planner/topographic_planner_node"
        self._ensure_active(debug_fqn)

        # Large 220x220 map so Dijkstra (h=0) takes long enough to cancel/preempt reliably
        map_pub = self.node.create_publisher(
            GridMap, "/debug_planner/grid_map", self.map_qos
        )
        map_pub.publish(_make_grid_map(rows=220, cols=220, resolution=0.1))
        time.sleep(0.35)

        client = ActionClient(
            self.node, ComputePathToPose, "/debug_planner/compute_path_to_pose"
        )
        self.assertTrue(client.wait_for_server(timeout_sec=10.0))

        # 1. Explicit cancel (plan strictly inside map interior so Dijkstra stays away from borders)
        long_goal = ComputePathToPose.Goal()
        long_goal.use_start = True
        long_goal.start = _make_pose("map", 0.0, 0.0)
        long_goal.goal = _make_pose("map", 9.0, 0.0)

        gh1 = self._wait_future(client.send_goal_async(long_goal))
        self.assertTrue(gh1.accepted)
        self._wait_future(gh1.cancel_goal_async())
        res1 = self._wait_future(gh1.get_result_async())
        self.assertIn(
            res1.status,
            (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED),
            f"Expected cancelled/aborted status, got {res1.status}",
        )

        # 2. Preemption: start a slow goal, immediately preempt with a short goal
        short_goal = ComputePathToPose.Goal()
        short_goal.use_start = True
        short_goal.start = _make_pose("map", 0.0, 0.0)
        short_goal.goal = _make_pose("map", 0.5, 0.0)

        gh_slow = self._wait_future(client.send_goal_async(long_goal))
        self.assertTrue(gh_slow.accepted)
        gh_fast = self._wait_future(client.send_goal_async(short_goal))
        self.assertTrue(gh_fast.accepted)

        res_slow = self._wait_future(gh_slow.get_result_async())
        res_fast = self._wait_future(gh_fast.get_result_async())

        self.assertNotEqual(
            res_slow.status,
            GoalStatus.STATUS_SUCCEEDED,
            "Preempted goal should not succeed",
        )
        self.assertEqual(res_fast.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertGreater(len(res_fast.result.path.poses), 2)

        client.destroy()
        self.node.destroy_publisher(map_pub)
