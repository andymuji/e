"""Explore a room by itself: send Nav2 to the nearest edge of the known map.

    ros2 launch robot_bringup base_explore.launch.py      (the real base)

Every second it looks at the live map from Cartographer and where the robot
is on it, and keeps one Nav2 goal running towards the most worthwhile
frontier. The rules for choosing, and for deciding the room is done, are in
robot_navigation.frontier and are tested without ROS.

SAFETY: a goal source, never a motion source. It publishes one thing, a
status line on `exploration_status`. It sends NavigateToPose goals, exactly as
the console does, and Nav2's velocity reaches the wheels only through the
Collision Monitor and the safety gate. It never publishes a velocity, and
never `emergency_stop_reset`: the tests read this file and fail if it does.

An emergency stop ENDS the run. The goal is cancelled and no new one is ever
sent, so resetting the stop leaves the robot standing where it is. Exploring
again is a person's decision: restart the launch. (A stop latched before the
run has started only delays the start.)
"""

from __future__ import annotations

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from robot_navigation.frontier import (
    Exploration,
    ExploreSettings,
    FrontierSettings,
    Goal,
    Grid,
    boundary_from_flat,
)

# What the gate says while its software stop is latched: "stop: <this>".
# test_frontier_explorer checks it against robot_safety's own text.
EMERGENCY_STOP_REASON = "emergency stop active"

# The gate and Cartographer both keep their last message for late joiners.
LATCHED = QoSProfile(
    depth=1,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

_RESULTS = {
    GoalStatus.STATUS_SUCCEEDED: "reached",
    GoalStatus.STATUS_CANCELED: "cancelled",
    GoalStatus.STATUS_ABORTED: "Nav2 could not get there",
}


def is_emergency_stop(state: str) -> bool:
    _, separator, reason = state.partition(":")
    return bool(separator) and reason.strip() == EMERGENCY_STOP_REASON


class FrontierExplorer(Node):
    def __init__(self) -> None:
        super().__init__("frontier_explorer")
        declare = self.declare_parameter
        declare("map_frame", "map")
        declare("base_frame", "base_link")
        declare("free_max", 49)
        declare("occupied_min", 65)
        declare("clearance", 0.25)
        declare("min_frontier_size", 0.3)
        declare("gain_weight", 1.0)
        declare("same_place", 0.5)
        declare("max_attempts", 2)
        declare("time_limit", 900.0)
        declare("settle_time", 10.0)
        declare("settle_maps", 3)
        declare("goal_timeout", 120.0)
        declare("period", 1.0)
        # Keep-in polygon in the map frame, as [x1, y1, x2, y2, ...]. The map
        # frame starts where Cartographer started, so this is measured from
        # where the robot stood at launch. Unset means no limit.
        declare("boundary", Parameter.Type.DOUBLE_ARRAY)

        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self._map_frame = str(value("map_frame"))
        self._base_frame = str(value("base_frame"))
        self._goal_timeout = float(value("goal_timeout"))
        self._settings = ExploreSettings(
            frontier=FrontierSettings(
                free_max=int(value("free_max")),
                occupied_min=int(value("occupied_min")),
                clearance_m=float(value("clearance")),
                min_size_m=float(value("min_frontier_size")),
            ),
            gain_weight=float(value("gain_weight")),
            same_place_m=float(value("same_place")),
            max_attempts=int(value("max_attempts")),
            time_limit=float(value("time_limit")),
            settle_time=float(value("settle_time")),
            settle_maps=int(value("settle_maps")),
            boundary=boundary_from_flat(self._boundary_values()),
        )
        period = float(value("period"))
        if not (math.isfinite(period) and period > 0):
            raise ValueError("period must be finite and positive")
        if not (math.isfinite(self._goal_timeout) and self._goal_timeout > 0):
            raise ValueError("goal_timeout must be finite and positive")

        self._grid: Grid | None = None
        self._gate_state: str | None = None
        self._run: Exploration | None = None
        self._goal: Goal | None = None
        self._handle = None
        self._waiting_for_acceptance = False
        self._sent_at = 0.0
        self._last_status = ""

        self._status = self.create_publisher(String, "exploration_status", LATCHED)
        self.create_subscription(OccupancyGrid, "map", self._on_map, LATCHED)
        self.create_subscription(String, "safety_state", self._on_safety_state, LATCHED)
        self._navigator = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.create_timer(period, self._tick)
        self._say("waiting for the safety gate, the map and Nav2")

    def _boundary_values(self) -> list[float]:
        """The keep-in polygon's numbers, or none when it was not given.

        A parameter declared by type alone has no value until one is passed,
        and reading it raises rather than returning None. Unhandled, that
        killed the node at every launch without a boundary - found by running
        base_explore against the simulator, 2026-12-16.
        """
        try:
            return list(self.get_parameter("boundary").value or [])
        except ParameterUninitializedException:
            return []

    # Inputs -------------------------------------------------------------

    def _on_map(self, message: OccupancyGrid) -> None:
        info = message.info
        q = info.origin.orientation
        if abs(q.x) > 1e-6 or abs(q.y) > 1e-6 or abs(2.0 * math.atan2(q.z, q.w)) > 1e-3:
            # Cartographer's grids are never rotated. A rotated one would put
            # every goal in the wrong place, so it is refused, not guessed at.
            self.get_logger().error(
                "ignoring a rotated map: frontiers would be misplaced"
            )
            return
        try:
            self._grid = Grid(
                info.width,
                info.height,
                info.resolution,
                info.origin.position.x,
                info.origin.position.y,
                message.data,
            )
        except ValueError as error:
            self.get_logger().error(f"ignoring an unusable map: {error}")

    def _on_safety_state(self, message: String) -> None:
        self._gate_state = message.data
        if is_emergency_stop(message.data) and self._run and self._run.finished is None:
            self._run.stop("emergency stop latched")
            self._cancel("emergency stop")
            self._say(f"finished: {self._run.finished}")

    def _robot_position(self) -> tuple[float, float] | None:
        try:
            t = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, Time()
            )
        except TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y)

    # The loop -----------------------------------------------------------

    def _tick(self) -> None:
        if self._run is not None and self._run.finished is not None:
            return
        if self._gate_state is None:
            return self._say("waiting for the safety gate to report")
        if is_emergency_stop(self._gate_state):
            # Only reachable before the run starts: once started, the stop
            # callback above has already finished it.
            return self._say("waiting: the emergency stop is latched")
        if self._grid is None:
            return self._say("waiting for the map")
        robot = self._robot_position()
        if robot is None:
            return self._say("waiting for the robot's position on the map")
        if not self._navigator.server_is_ready():
            return self._say("waiting for Nav2")

        now = self._now()
        if self._run is None:
            self._run = Exploration(self._settings, now)
            self.get_logger().info("exploration started")
        if self._waiting_for_acceptance:
            return
        if self._handle is not None:
            if now - self._sent_at > self._goal_timeout:
                self._cancel("the goal took too long")
            elif not self._run.still_worth_it(self._grid, self._goal):
                self._cancel("that frontier has already been seen past")
            return

        goal = self._run.next_goal(self._grid, robot, now)
        if goal is None:
            if self._run.finished is None:
                return self._say("looking: no frontier in sight yet")
            return self._say(f"finished: {self._run.finished}")
        self._send(goal, now)

    # Nav2 ---------------------------------------------------------------

    def _send(self, goal: Goal, now: float) -> None:
        request = NavigateToPose.Goal()
        request.pose = PoseStamped()
        request.pose.header.frame_id = self._map_frame
        request.pose.header.stamp = self.get_clock().now().to_msg()
        request.pose.pose.position.x = goal.x
        request.pose.pose.position.y = goal.y
        request.pose.pose.orientation.z = math.sin(goal.yaw / 2.0)
        request.pose.pose.orientation.w = math.cos(goal.yaw / 2.0)
        self._goal = goal
        self._sent_at = now
        self._waiting_for_acceptance = True
        self._navigator.send_goal_async(request).add_done_callback(self._on_accepted)
        self._say(f"exploring: heading for ({goal.x:.2f}, {goal.y:.2f})")

    def _on_accepted(self, future) -> None:
        self._waiting_for_acceptance = False
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warning("Nav2 refused the goal")
            return
        if self._run is None or self._run.finished is not None:
            # Stopped while Nav2 was still accepting it: it must not run.
            handle.cancel_goal_async()
            return
        self._handle = handle
        handle.get_result_async().add_done_callback(
            lambda result, h=handle: self._on_result(h, result)
        )

    def _on_result(self, handle, future) -> None:
        if self._handle is handle:
            self._handle = None
        status = future.result().status
        self.get_logger().info(f"goal {_RESULTS.get(status, f'ended ({status})')}")

    def _cancel(self, why: str) -> None:
        if self._handle is not None:
            self.get_logger().info(f"cancelling the goal: {why}")
            self._handle.cancel_goal_async()
            self._handle = None

    # Output -------------------------------------------------------------

    def _say(self, status: str) -> None:
        if status != self._last_status:
            self._last_status = status
            self._status.publish(String(data=status))
            self.get_logger().info(status)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def destroy_node(self) -> bool:
        self._cancel("shutting down")
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
