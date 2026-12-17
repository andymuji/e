r"""Let the mecanum base explore and map a room by itself.

On the Pi, in tmux so a dropped ssh session does not end the run:

    ros2 launch robot_bringup base_explore.launch.py
    ros2 launch robot_bringup base_explore.launch.py time_limit:=300.0 \
        serial_port:=/dev/serial/by-id/usb-MicroPython_...

Watch from the Mac with Foxglove on port 8765 (the map, the scan, and the
`exploration_status` line). Stop it with the console's software stop, or with
a single Ctrl-C here. Save the map afterwards as for base_mapping.launch.py.

What it starts, all on the real clock:

    car_mapping.launch.py     lidar, its position, Cartographer (map and
                              map->odom), recorder, watch-only Foxglove
    frontier_explorer         picks the next edge of the map, sends Nav2 a goal
    Nav2                      plans and steers, on to /cmd_vel_raw
    collision_monitor         /cmd_vel_raw -> /cmd_vel_requested, slows or stops
    robot_safety (the gate)   /cmd_vel_requested -> /cmd_vel, the one authority
    robot_base (the driver)   /cmd_vel -> USB serial -> Pico -> motors

The motion path is navigation.launch.py's, unchanged: every Nav2 node that can
emit a velocity, behavior_server included, is remapped onto the Collision
Monitor's input, and the gate is the only publisher of /cmd_vel. The explorer
only sends goals. test_cmd_vel_topology.py and test_base_explore_launch.py
check all of this from the source.

THE GATE. It loads safety_navigation.yaml as it is: the derived stop and
caution distances are never restated here. Two settings are overridden after
it, and only these two:
  - use_sim_time: false. On the Pi there is no /clock (see base_mapping).
  - max_localization_covariance: -1 (off). That check reads amcl_pose, and no
    AMCL runs while the map is still being built. Cartographer publishes no
    covariance, so with the check on the gate would hold the robot still
    forever. The localization FRESHNESS check stays on: the gate still stops
    if Cartographer's map->odom goes quiet for localization_timeout.
    What is lost: a pose that is fresh but wrong. Cartographer can jump when
    it closes a loop. The Collision Monitor and the gate's own distance check
    still act on the live scan, which does not depend on the pose at all.

SPEED. Exploring is capped at EXPLORE_SPEED, below base.yaml's
max_linear_speed, in two places: Nav2's controller (so it plans for the speed
the base will really do) and the driver (the hard ceiling, whatever Nav2 asks).

BASE_FOOTPRINT. nav2.yaml and the Collision Monitor work in base_footprint,
which the simulator's URDF provides. The base runs no robot description, so a
fixed identity transform from base_link stands in for it rather than a second
copy of nav2.yaml.

SAFETY. Per AGENTS.md, the physical robot needs its independently wired
emergency stop, and a floor run needs the tether, the marked exclusion zone
and a second person holding the stop. The software stop ends this run for
good - resetting it does not restart exploring - but it is secondary to that
button. Until the stop tests in docs/safety/safety-test-procedure.md pass,
run this only with the chassis raised.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# m/s. Lower than base.yaml's max_linear_speed; the tests check.
EXPLORE_SPEED = 0.15

# Every Nav2 node started here that can put a velocity on the wire.
VELOCITY_SOURCES = ("controller_server", "behavior_server")

# No map_server and no AMCL: Cartographer supplies the map and map->odom.
# The gate is absent on purpose: see test_the_gate_is_not_under_lifecycle_control.
MANAGED_NODES = [
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
]


def generate_launch_description() -> LaunchDescription:
    bringup_share = Path(get_package_share_directory("robot_bringup"))
    config = bringup_share / "config"
    nav2_params = str(config / "nav2.yaml")
    real_clock = {"use_sim_time": False}

    # The one remap that keeps Nav2 behind the gate, as in navigation.launch.py.
    gated = [("/cmd_vel", "/cmd_vel_raw")]

    return LaunchDescription([
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyACM0",
            description="The Pico's USB serial port.",
        ),
        # car_mapping.launch.py reads `label` for the recording's name.
        DeclareLaunchArgument(
            "label",
            default_value="base-explore",
            description="Name of the recording, under ~/robot_runs/.",
        ),
        DeclareLaunchArgument(
            "time_limit",
            default_value="600.0",
            description="Seconds of exploring before it stops where it is.",
        ),

        # Lidar, its position, Cartographer, recorder, watch-only Foxglove.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(bringup_share / "launch" / "car_mapping.launch.py")
            ),
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_link_to_base_footprint",
            output="screen",
            arguments=[
                "--frame-id", "base_link",
                "--child-frame-id", "base_footprint",
            ],
            parameters=[real_clock],
        ),

        # Chooses destinations. Publishes only its status line.
        Node(
            package="robot_navigation",
            executable="frontier_explorer",
            name="frontier_explorer",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "base_frame": "base_link",
                "time_limit": ParameterValue(
                    LaunchConfiguration("time_limit"), value_type=float
                ),
            }],
        ),

        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[nav2_params, {
                "use_sim_time": False,
                "FollowPath.max_vel_x": EXPLORE_SPEED,
                "FollowPath.max_speed_xy": EXPLORE_SPEED,
            }],
            remappings=gated,
        ),

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[nav2_params, real_clock],
        ),

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[nav2_params, real_clock],
            remappings=gated,
        ),

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[nav2_params, real_clock],
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "autostart": True,
                "node_names": MANAGED_NODES,
            }],
        ),

        # The constraint layer between Nav2 and the gate, from its own file.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(bringup_share / "launch" / "collision_monitor.launch.py")
            ),
            launch_arguments={"use_sim_time": "false"}.items(),
        ),

        # The one publisher of /cmd_vel. Not under lifecycle management.
        Node(
            package="robot_safety",
            executable="safety_node",
            name="safety_controller",
            output="screen",
            # The overrides come last so they win over the file. See THE GATE.
            parameters=[
                str(config / "safety_navigation.yaml"),
                {"use_sim_time": False, "max_localization_covariance": -1.0},
            ],
        ),

        # The hardware consumer of /cmd_vel. base.yaml already sets the real
        # clock; only the speed is lowered.
        Node(
            package="robot_base",
            executable="base_node",
            name="base_driver",
            output="screen",
            parameters=[
                str(config / "base.yaml"),
                {
                    "serial_port": LaunchConfiguration("serial_port"),
                    "max_linear_speed": EXPLORE_SPEED,
                },
            ],
        ),
    ])
