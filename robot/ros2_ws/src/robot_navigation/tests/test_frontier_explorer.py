"""The explorer chooses destinations and nothing else.

Read as source rather than imported, so these run without ROS: a goal source
that could publish a velocity, or reset a stop, would be a motion authority
in disguise, and that must fail on a PC long before it reaches a robot.
"""

from __future__ import annotations

import ast
from pathlib import Path
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
SRC = PACKAGE.parent
NODE = PACKAGE / "robot_navigation" / "frontier_explorer.py"

FORBIDDEN_TOPICS = {
    "cmd_vel",
    "cmd_vel_requested",
    "cmd_vel_raw",
    "emergency_stop",
    "emergency_stop_reset",
}


def _calls(tree: ast.AST, method: str) -> list[ast.Call]:
    return [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == method
    ]


class ExplorerIsAGoalSourceOnly(unittest.TestCase):
    def setUp(self) -> None:
        self.source = NODE.read_text()
        self.tree = ast.parse(self.source)

    def test_it_publishes_only_its_status_line(self) -> None:
        publishers = _calls(self.tree, "create_publisher")
        self.assertEqual(len(publishers), 1, "one publisher: exploration_status")
        (call,) = publishers
        message_type, topic = call.args[0], call.args[1]
        self.assertIsInstance(message_type, ast.Name)
        self.assertEqual(message_type.id, "String")
        self.assertIsInstance(topic, ast.Constant)
        self.assertEqual(topic.value, "exploration_status")

    def test_it_never_names_a_velocity_or_a_stop_reset_topic(self) -> None:
        strings = {
            node.value
            for node in ast.walk(self.tree)
            if isinstance(node, ast.Constant) and isinstance(node.value, str)
        }
        self.assertFalse(strings & FORBIDDEN_TOPICS)
        self.assertFalse(strings & {"/" + topic for topic in FORBIDDEN_TOPICS})

    def test_it_imports_no_velocity_message(self) -> None:
        for node in ast.walk(self.tree):
            if isinstance(node, ast.ImportFrom) and node.module == "geometry_msgs.msg":
                names = {alias.name for alias in node.names}
                self.assertFalse(names & {"Twist", "TwistStamped"})

    def test_its_stop_text_is_the_gates(self) -> None:
        # If the gate ever rewords its latched reason, the explorer would stop
        # recognising a stop and keep sending goals behind it.
        gate = (
            SRC / "robot_safety" / "robot_safety" / "safety_controller.py"
        ).read_text()
        constant = next(
            node.value.value
            for node in ast.walk(self.tree)
            if isinstance(node, ast.Assign)
            and any(
                isinstance(t, ast.Name) and t.id == "EMERGENCY_STOP_REASON"
                for t in node.targets
            )
        )
        self.assertIn(f'_stop("{constant}")', gate)

    def test_it_is_installed_as_a_command(self) -> None:
        setup = (PACKAGE / "setup.py").read_text()
        self.assertIn(
            "frontier_explorer = robot_navigation.frontier_explorer:main", setup
        )


class StopRecognitionTests(unittest.TestCase):
    """The parser itself, when the node module can be imported."""

    def setUp(self) -> None:
        try:
            from robot_navigation.frontier_explorer import is_emergency_stop
        except ImportError as error:  # no ROS on this machine
            self.skipTest(f"rclpy not available: {error}")
        self.is_stop = is_emergency_stop

    def test_the_latched_line_is_a_stop(self) -> None:
        self.assertTrue(self.is_stop("stop: emergency stop active"))

    def test_other_stops_are_not(self) -> None:
        self.assertFalse(self.is_stop("stop: obstacle within stop distance"))
        self.assertFalse(self.is_stop("clear: ok"))
        self.assertFalse(self.is_stop("emergency stop active"))


class NodeStartsTests(unittest.TestCase):
    """The node comes up with the settings base_explore.launch.py gives it.

    It once died at every launch: the optional `boundary` parameter, declared
    by type with no value, raised when read. Only starting the node shows it.
    """

    def start(self, *parameters: str):
        try:
            import rclpy
            from robot_navigation.frontier_explorer import FrontierExplorer
        except ImportError as error:  # no ROS on this machine
            self.skipTest(f"rclpy not available: {error}")
        arguments = ["--ros-args"]
        for parameter in parameters:
            arguments += ["-p", parameter]
        rclpy.init(args=arguments)
        self.addCleanup(rclpy.try_shutdown)
        node = FrontierExplorer()
        self.addCleanup(node.destroy_node)
        return node

    def test_it_starts_with_no_boundary(self) -> None:
        node = self.start("base_frame:=base_link", "time_limit:=600.0")
        self.assertEqual(node._settings.boundary, ())

    def test_a_boundary_is_still_read_when_given(self) -> None:
        node = self.start("boundary:=[0.0, 0.0, 2.0, 0.0, 2.0, 2.0]")
        self.assertEqual(
            node._settings.boundary, ((0.0, 0.0), (2.0, 0.0), (2.0, 2.0))
        )


if __name__ == "__main__":
    unittest.main()
