"""Checks on base_explore.launch.py: the base exploring a room by itself.

test_cmd_vel_topology.py already proves, for every launch file, that only
the gate publishes /cmd_vel and every steering node is behind it. These are
the rules that belong to exploring alone:

- The gate keeps every derived distance from the guarded file, and only two
  settings are overridden on top of it: the clock, and the covariance check
  that no AMCL is running to satisfy. Freshness of the pose stays on.
- Exploring is slower than driving by hand, in Nav2 AND in the driver.
- Everything is on the real clock: a node on sim time on the Pi measures
  every age as zero.
- No map_server or AMCL is managed, and the gate is never managed.
"""

import ast
from pathlib import Path
import re
import unittest

import yaml

SHARE = Path(__file__).resolve().parents[1]
CONFIG = SHARE / "config"
LAUNCH = SHARE / "launch" / "base_explore.launch.py"


def params(name: str, node: str) -> dict:
    return yaml.safe_load((CONFIG / name).read_text())[node]["ros__parameters"]


class ExploreLaunch:
    def __init__(self) -> None:
        self.source = LAUNCH.read_text()
        self.tree = ast.parse(self.source)
        # Every name assigned exactly once, at module level or inside
        # generate_launch_description. A name set twice cannot be followed.
        assigned: dict[str, list[ast.expr]] = {}
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name):
                        assigned.setdefault(target.id, []).append(node.value)
        self.constants = {
            name: values[0] for name, values in assigned.items() if len(values) == 1
        }
        self.nodes: dict[str, ast.Call] = {}
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "Node":
                name = ast.literal_eval(self.keyword(node, "name"))
                self.assertUnique(name)
                self.nodes[name] = node

    def assertUnique(self, name: str) -> None:
        if name in self.nodes:
            raise AssertionError(f"two nodes named {name}")

    @staticmethod
    def keyword(call: ast.Call, name: str) -> ast.expr | None:
        return next((k.value for k in call.keywords if k.arg == name), None)

    def constant(self, name: str) -> object:
        return ast.literal_eval(self.constants[name])

    def text(self, node: str, keyword: str) -> object:
        return ast.literal_eval(self.keyword(self.nodes[node], keyword))

    def parameter_entries(self, node: str) -> list[ast.expr]:
        value = self.keyword(self.nodes[node], "parameters")
        if value is None:
            return []
        if isinstance(value, ast.Name):
            value = self.constants[value.id]
        return list(value.elts)

    def overrides(self, node: str) -> dict[str, object]:
        """Every literal dict entry in a node's parameters, later ones winning."""
        found: dict[str, object] = {}
        for element in self.parameter_entries(node):
            if isinstance(element, ast.Name):
                element = self.constants[element.id]
            if isinstance(element, ast.Dict):
                for key, value in zip(element.keys, element.values, strict=True):
                    if isinstance(value, ast.Name) and value.id in self.constants:
                        value = self.constants[value.id]
                    try:
                        found[ast.literal_eval(key)] = ast.literal_eval(value)
                    except ValueError:
                        found[ast.literal_eval(key)] = value
        return found

    def parameter_files(self, node: str) -> list[str]:
        files = []
        for element in self.parameter_entries(node):
            if isinstance(element, ast.Name):
                element = self.constants[element.id]
            for part in ast.walk(element):
                if isinstance(part, ast.Constant) and str(part.value).endswith(".yaml"):
                    files.append(Path(part.value).name)
        return files

    def clock(self, node: str) -> object:
        """use_sim_time as the node will see it: an override, else its file."""
        overrides = self.overrides(node)
        if "use_sim_time" in overrides:
            return overrides["use_sim_time"]
        for name in reversed(self.parameter_files(node)):
            document = yaml.safe_load((CONFIG / name).read_text())
            section = document.get(node, {}).get("ros__parameters", {})
            if "use_sim_time" in section:
                return section["use_sim_time"]
        return None

    def remappings(self, node: str) -> list[tuple[str, str]]:
        value = self.keyword(self.nodes[node], "remappings")
        if value is None:
            return []
        if isinstance(value, ast.Name):
            value = self.constants[value.id]
        return [tuple(ast.literal_eval(pair)) for pair in value.elts]


class GateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.launch = ExploreLaunch()

    def test_the_gate_loads_the_navigation_settings_file(self) -> None:
        self.assertEqual(
            self.launch.parameter_files("safety_controller"), ["safety_navigation.yaml"]
        )

    def test_only_the_clock_and_the_covariance_check_are_overridden(self) -> None:
        self.assertEqual(
            self.launch.overrides("safety_controller"),
            {"use_sim_time": False, "max_localization_covariance": -1.0},
        )

    def test_the_override_is_last_so_it_wins(self) -> None:
        self.assertIsInstance(
            self.launch.parameter_entries("safety_controller")[-1], ast.Dict
        )

    def test_the_pose_must_still_be_fresh(self) -> None:
        # The covariance check goes; this one must not.
        navigation = params("safety_navigation.yaml", "safety_controller")
        self.assertIs(navigation["require_localization"], True)
        self.assertGreater(navigation["localization_timeout"], 0)
        self.assertNotIn(
            "require_localization", self.launch.overrides("safety_controller")
        )
        self.assertNotIn(
            "localization_timeout", self.launch.overrides("safety_controller")
        )

    def test_no_derived_distance_is_written_in_this_file(self) -> None:
        for name in ("stop_distance", "caution_distance", "max_speed"):
            with self.subTest(name=name):
                self.assertIsNone(re.search(rf"\b{name}\b", self.launch.source))


class SpeedTests(unittest.TestCase):
    def setUp(self) -> None:
        self.launch = ExploreLaunch()
        self.speed = self.launch.constant("EXPLORE_SPEED")

    def test_exploring_is_slower_than_driving_by_hand(self) -> None:
        base = params("base.yaml", "base_driver")
        self.assertGreater(self.speed, 0)
        self.assertLessEqual(self.speed, base["max_linear_speed"])

    def test_the_driver_enforces_it(self) -> None:
        self.assertEqual(
            self.launch.overrides("base_driver")["max_linear_speed"], self.speed
        )

    def test_nav2_plans_for_it(self) -> None:
        follow = params("nav2.yaml", "controller_server")["FollowPath"]
        overrides = self.launch.overrides("controller_server")
        for key in ("max_vel_x", "max_speed_xy"):
            with self.subTest(key=key):
                self.assertEqual(overrides[f"FollowPath.{key}"], self.speed)
                self.assertLessEqual(self.speed, follow[key])


class ClockTests(unittest.TestCase):
    def test_every_node_started_here_is_on_the_real_clock(self) -> None:
        launch = ExploreLaunch()
        for name in launch.nodes:
            with self.subTest(node=name):
                self.assertIs(launch.clock(name), False)

    def test_the_collision_monitor_is_included_on_the_real_clock(self) -> None:
        source = LAUNCH.read_text()
        self.assertIn("collision_monitor.launch.py", source)
        self.assertIn('launch_arguments={"use_sim_time": "false"}', source)


class Nav2Tests(unittest.TestCase):
    def setUp(self) -> None:
        self.launch = ExploreLaunch()

    def test_every_velocity_source_is_started_and_remapped_onto_the_monitor(
        self,
    ) -> None:
        sources = self.launch.constant("VELOCITY_SOURCES")
        self.assertIn("behavior_server", sources)
        for name in sources:
            with self.subTest(node=name):
                self.assertIn(name, self.launch.nodes)
                self.assertEqual(
                    self.launch.remappings(name), [("/cmd_vel", "/cmd_vel_raw")]
                )

    def test_the_lifecycle_manager_runs_nav2_and_nothing_else(self) -> None:
        managed = self.launch.constant("MANAGED_NODES")
        self.assertEqual(
            set(managed),
            {"controller_server", "planner_server", "behavior_server", "bt_navigator"},
        )
        for name in managed:
            self.assertIn(name, self.launch.nodes)
        self.assertNotIn("safety_controller", managed)
        self.assertNotIn("amcl", self.launch.nodes)
        self.assertNotIn("map_server", self.launch.nodes)

    def test_nav2_frames_are_provided(self) -> None:
        # nav2.yaml works in base_footprint; the base has no URDF to supply it.
        frames = params("nav2.yaml", "bt_navigator")["robot_base_frame"]
        arguments = ast.literal_eval(
            self.launch.keyword(
                self.launch.nodes["base_link_to_base_footprint"], "arguments"
            )
        )
        self.assertEqual(frames, "base_footprint")
        self.assertEqual(
            arguments, ["--frame-id", "base_link", "--child-frame-id", "base_footprint"]
        )


class ExplorerTests(unittest.TestCase):
    def test_the_explorer_is_started_unremapped_on_the_bases_frame(self) -> None:
        launch = ExploreLaunch()
        self.assertEqual(launch.text("frontier_explorer", "package"), "robot_navigation")
        self.assertEqual(launch.remappings("frontier_explorer"), [])
        self.assertEqual(launch.overrides("frontier_explorer")["base_frame"], "base_link")

    def test_the_driver_is_unremapped(self) -> None:
        self.assertEqual(ExploreLaunch().remappings("base_driver"), [])


if __name__ == "__main__":
    unittest.main()
