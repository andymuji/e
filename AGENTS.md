# Robot Project

<!-- This is the one instruction file for this repository. Codex, Claude Code
     and other coding agents all read it. CLAUDE.md is a one-line pointer at
     this file, because Claude Code only looks for that name - do not paste a
     copy of these rules into it, or the two will drift and the copy will be
     the one missing a safety rule. -->

ROS 2-based assistive robot for elder care. See [docs/decisions/0001-ros-baseline.md](docs/decisions/0001-ros-baseline.md) for architecture decisions and [docs/safety/safety-test-procedure.md](docs/safety/safety-test-procedure.md) before running anything on hardware.

## Baseline

- Ubuntu 24.04
- ROS 2 Jazzy Jalisco
- Gazebo Harmonic
- Python 3
- Apache-2.0 license

## Environment

`.devcontainer/devcontainer.json` provides ROS 2 Jazzy, Gazebo Harmonic, colcon,
ruff, the GitHub CLI, and the Claude Code CLI. A GitHub Codespace started
without rebuilding into that container has Python and ruff only - no
`/opt/ros`, no `colcon`, no `gz`. The Python checks below run either way;
anything under "For ROS package work" needs the container (VS Code command
palette: **Dev Containers: Rebuild Container**).

## Packages

- `robot_bringup` - launch files, parameters, simulation worlds, the test-room map
- `robot_console` - the operator console (`web_ui`) served against a live ROS graph
- `robot_core`
- `robot_description` - URDF/xacro, RViz config
- `robot_locations`
- `robot_navigation`
- `robot_safety`
- `robot_telemetry` - records a run, and checks the recording against the safety rules
- `robot_voice`

The URDF dimensions are placeholders. Nav2 footprints, inflation radii, and the
`robot_safety` distances all derive from them, so they must be replaced with
measured values before any hardware test.

## Safety Rules

- Every requested motion command must pass through `robot_safety` before reaching the hardware controller.
- The software emergency stop is secondary; the physical robot requires an independently wired emergency stop.
- The software emergency stop is latched. Only an explicit reset on `emergency_stop_reset` releases it; a `false` on `emergency_stop` must never do so.
- Loss of the command stream is a stop condition, not a reason to hold the last velocity. Both `sensor_timeout` and `command_timeout` fail closed.
- Do not run hardware tests without the documented tether, exclusion zone, and second operator.
- Do not connect another node directly to the motor controller's velocity input.
  The one exception is the bench test, in two parts. First, over USB: `robot_base/wheel_test.py`, approved by the owner on 2026-11-04, and its web page `robot_base/wheel_test_site.py`, approved on 2026-11-06. Both talk straight to the Pico, skip the gate, and are for wheels in the air only. The page stays on this computer: it listens on 127.0.0.1 only, has no login, and must not be opened to the network or merged into the operator console.
  Second, `wheel_test_site --wifi`, approved by the owner on 2026-12-16: the same page reaches a Pico loaded with `pico.py load-wifi` over the Pico's own password-protected Wi-Fi, with signed commands. Wheels in the air only; the page itself still listens on 127.0.0.1 only.
- `robot_telemetry` only listens. It publishes nothing - never a velocity, never `emergency_stop_reset`. A recorder that can act is no longer a witness.
- The operator console may request destinations and work the *software* stop. It never publishes a velocity, and the physical stop is independent of it.
- Nothing in `robot_voice` publishes `emergency_stop_reset`. A voice that can undo a stop is not a stop.
- Motion path: `/cmd_vel_requested` -> `robot_safety` -> `/cmd_vel` -> driver or Gazebo DiffDrive. Nothing else publishes `/cmd_vel`. Under Nav2 there is one more layer in front: `/cmd_vel_raw` -> `nav2_collision_monitor` -> `/cmd_vel_requested`. The monitor is a constraint, never an authority - it can only reduce a velocity already asked for, and it has no path to `/cmd_vel`.
- Nav2 is a motion source, not a motion authority. Every Nav2 node that can emit a velocity has `cmd_vel` remapped off the wheels - onto `cmd_vel_raw`, the Collision Monitor's input - including `behavior_server`: its recovery behaviours drive the robot, and they run when something has already gone wrong. All velocity sources must move together; one left pointing at `cmd_vel_requested` skips the monitor silently.
- The safety gate is never put under lifecycle management. The lifecycle manager deactivates its nodes on failure, and the gate has to still be running then.
- `stop_distance` and `caution_distance` are derived from `robot_bringup/config/base_dynamics.yaml`, and the Nav2 footprint and inflation radius from the URDF dimensions. Do not hand-edit them; change the inputs. The tests recompute both and fail on drift, and `.claude/hooks/guard-derived-distances.sh` refuses agent edits that touch either value in `safety.yaml`.

## Development Checks

From the repository root:

```bash
.claude/skills/run-checks/check.sh          # every test suite, compileall, ruff
.claude/skills/run-checks/check.sh tests    # suites only (add -v for verbose)
.claude/skills/run-checks/check.sh lint     # ruff only
.claude/skills/run-checks/check.sh compile  # compileall only
```

The script sets the `PYTHONPATH` the suites need; `python3 -m unittest` run
directly without it fails on imports. CI runs the same script, so a green local
run and a green pipeline cannot drift apart.

For ROS package work, source Jazzy first and build from `robot/ros2_ws`:

```bash
source /opt/ros/jazzy/setup.bash
cd robot/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Run the simulation with `ros2 launch robot_bringup simulation.launch.py`, and
drive it from a second terminal with `ros2 launch robot_bringup teleop.launch.py`.
Where there is no display, add `rviz:=false headless:=true`. To watch it
from another computer, start `ros2 launch robot_bringup viewer.launch.py` and
connect the Foxglove app to port 8765; the viewer is watch-only and its test
fails if it is ever allowed to publish, call services, or set parameters. Map with
`slam.launch.py` (`navigation.launch.py slam:=true` navigates on the map as it
is being built), then navigate with `navigation.launch.py`, which now defaults
to the committed `test_room` map.

On the proof-of-concept Pi, map a real room with
`ros2 launch robot_bringup car_mapping.launch.py` (lidar only, real clock,
watch-only Foxglove, recorded); it needs `ldlidar_ros2` built from source -
see that file.
With the wheeled base (Stage 3 on), `base_mapping.launch.py` adds the gate and
the `robot_base` driver; drive it over ssh with `teleop_twist_keyboard`
remapped to `cmd_vel_requested`, never `cmd_vel`.
`base_explore.launch.py` lets the base map a room by itself (Stage 7 of the
POC plan): Nav2 under the gate as above, with `frontier_explorer` choosing
goals. It sends goals only, and a software stop ends the run for good.
`robot/scripts/setup-pi.sh` sets the Pi up; clone the branch it is on, not
`main`.

That map is generated from the world file, not driven: it has the same status
as the placeholder URDF dimensions and for the same reason. **No robot has yet
driven to a goal, in simulation or anywhere else.** The stack comes up, the
graph is correct, and the first goal-reaching run is still bring-up work.

The resident's tablet page is served beside the developer console from the
same backend: `web_ui/app.py`'s `main()` puts the console on
`http://127.0.0.1:8080` and the resident page on `http://127.0.0.1:8081`
(`RESIDENT_HOST=0.0.0.0` to reach it from a tablet on the home Wi-Fi; there is
no login, so home testing only). Under ROS, `console.launch.py` takes
`resident_host:=` and `resident_port:=` the same way. Both pages answer only
to an IP address or `localhost`; a name such as `robot.local` must be listed
in `ALLOWED_HOSTS` (`allowed_hosts:=` under ROS), which blocks DNS rebinding.
The page can send the
robot to a saved room, cancel the trip, and engage the software stop. It
cannot reset the stop: its server refuses that, and everything else not on its
allow-list. A stop pressed there is released from the developer console.

Set `ROS_DOMAIN_ID` when more than one person or agent is working: ROS
defaults to a shared domain, and a stray node from another workspace shows up
in your topic graph as if it were yours.
