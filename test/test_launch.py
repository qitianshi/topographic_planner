"""Launch-file integration tests for launch/topographic_planner.launch.py."""

from __future__ import annotations

import os
from pathlib import Path
import threading
import time
from typing import Callable
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from grid_map_msgs.msg import GridMap, GridMapInfo
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path as NavPath
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, Header, MultiArrayDimension
from visualization_msgs.msg import MarkerArray


def _make_grid_map(
    rows: int,
    cols: int,
    resolution: float,
    frame_id: str = "map",
    elev_fn: Callable[[float, float], float] = lambda _x, _y: 0.5,
    trav_fn: Callable[[float, float], float] = lambda _x, _y: 0.0,
) -> GridMap:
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
    msg.layers = ["elevation", "traversability"]
    msg.basic_layers = ["elevation", "traversability"]
    msg.data = [pack(elev_fn), pack(trav_fn)]
    msg.outer_start_index = 0
    msg.inner_start_index = 0
    return msg


def _make_pose(frame_id: str, x: float, y: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0
    return pose


@pytest.mark.launch_test
def generate_test_description() -> LaunchDescription:
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    pkg_share = Path(get_package_share_directory("topographic_planner"))
    launch_file = pkg_share / "launch" / "topographic_planner.launch.py"

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_file))
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestTopographicPlannerLaunch(unittest.TestCase):
    """Integration tests for the default topographic_planner.launch.py bringup."""

    node: Node
    executor: SingleThreadedExecutor
    spin_thread: threading.Thread

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("test_launch_client")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.spin_thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin_thread.start()

    @classmethod
    def tearDownClass(cls) -> None:
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait_future(self, future: rclpy.Future, timeout_sec: float = 10.0) -> object:
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertTrue(future.done(), f"Timed out after {timeout_sec}s waiting for future")
        return future.result()

    def test_launch_auto_activates_node(self) -> None:
        """Tests that topographic_planner.launch.py auto-configures and activates.

        Expects topographic_planner_node to reach PRIMARY_STATE_ACTIVE without
        external lifecycle commands and expose /compute_path_to_pose.
        """
        get_state = self.node.create_client(
            GetState, "/topographic_planner_node/get_state"
        )
        self.assertTrue(
            get_state.wait_for_service(timeout_sec=10.0),
            "Lifecycle get_state service did not become available",
        )

        deadline = time.monotonic() + 10.0
        current_state_id = State.PRIMARY_STATE_UNKNOWN
        while time.monotonic() < deadline:
            resp = self._wait_future(get_state.call_async(GetState.Request()))
            current_state_id = resp.current_state.id
            if current_state_id == State.PRIMARY_STATE_ACTIVE:
                break
            time.sleep(0.05)

        self.assertEqual(
            current_state_id,
            State.PRIMARY_STATE_ACTIVE,
            "Node did not auto-transition to active state",
        )

        action_client = ActionClient(
            self.node, ComputePathToPose, "/compute_path_to_pose"
        )
        self.assertTrue(
            action_client.wait_for_server(timeout_sec=10.0),
            "/compute_path_to_pose action server not available",
        )

    def test_default_launch_plans_path_and_suppresses_search_tree(self) -> None:
        """Tests end-to-end planning under the default launch parameters.

        Publishes a transient_local GridMap and sends a valid ComputePathToPose
        goal. Expects SUCCEEDED with a non-empty path matching /plan, and
        expects nothing published on /search_tree since publish_search_tree
        defaults to false.
        """
        plans_received: list[NavPath] = []
        trees_received: list[MarkerArray] = []

        plan_sub = self.node.create_subscription(
            NavPath, "/plan", lambda msg: plans_received.append(msg), 10
        )
        tree_sub = self.node.create_subscription(
            MarkerArray, "/search_tree", lambda msg: trees_received.append(msg), 10
        )

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        map_pub = self.node.create_publisher(GridMap, "/grid_map", map_qos)
        map_pub.publish(_make_grid_map(rows=30, cols=30, resolution=0.1))

        # Wait briefly for subscriptions and latched map delivery
        time.sleep(0.3)

        action_client = ActionClient(
            self.node, ComputePathToPose, "/compute_path_to_pose"
        )
        self.assertTrue(action_client.wait_for_server(timeout_sec=10.0))

        goal = ComputePathToPose.Goal()
        goal.use_start = True
        goal.start = _make_pose("map", -1.0, 0.0)
        goal.goal = _make_pose("map", 1.0, 0.0)

        goal_handle = self._wait_future(action_client.send_goal_async(goal))
        self.assertTrue(goal_handle.accepted, "Goal was rejected by active server")
        wrapped = self._wait_future(goal_handle.get_result_async())

        self.assertEqual(wrapped.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(wrapped.result.error_code, ComputePathToPose.Result.NONE)
        self.assertGreater(len(wrapped.result.path.poses), 2)

        deadline = time.monotonic() + 2.0
        while not plans_received and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(len(plans_received), 1)
        self.assertEqual(
            len(plans_received[0].poses), len(wrapped.result.path.poses)
        )

        # Give DDS a brief window to confirm nothing arrives on /search_tree
        time.sleep(0.2)
        self.assertEqual(
            len(trees_received),
            0,
            "Expected no /search_tree markers when publish_search_tree is false",
        )

        self.node.destroy_subscription(plan_sub)
        self.node.destroy_subscription(tree_sub)
        self.node.destroy_publisher(map_pub)
