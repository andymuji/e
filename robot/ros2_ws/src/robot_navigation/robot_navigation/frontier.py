"""Frontier exploration: where to drive next to see more of the room.

A frontier is the edge between floor the map knows is free and space it has
never seen. Driving to one lets the lidar see past it; when no reachable
frontier is left, the room is mapped.

Pure Python, no ROS, so every rule here is tested on a PC.
frontier_explorer.py is the thin node that feeds it the map and the robot's
position and hands its answers to Nav2.

SAFETY: this chooses destinations, nothing else. A destination becomes a Nav2
goal; Nav2's velocity goes through the Collision Monitor and the safety gate
like any other request. Nothing here can make the robot move faster, closer
to an obstacle, or past a stop.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass
import math

Cell = tuple[int, int]
Point = tuple[float, float]

# nav_msgs/OccupancyGrid: -1 is unknown, 0..100 is the chance a cell is occupied.
UNKNOWN = -1

_FOUR = ((1, 0), (-1, 0), (0, 1), (0, -1))
_EIGHT = _FOUR + ((1, 1), (1, -1), (-1, 1), (-1, -1))


@dataclass(frozen=True)
class Grid:
    """An occupancy grid in the map frame, unrotated: cell (0, 0) at origin."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: Sequence[int]

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("grid dimensions must be positive")
        if not (math.isfinite(self.resolution) and self.resolution > 0):
            raise ValueError("grid resolution must be finite and positive")
        if not (math.isfinite(self.origin_x) and math.isfinite(self.origin_y)):
            raise ValueError("grid origin must be finite")
        if len(self.data) != self.width * self.height:
            raise ValueError(
                f"grid data has {len(self.data)} cells, expected "
                f"{self.width} x {self.height}"
            )

    def value(self, cell: Cell) -> int:
        x, y = cell
        return self.data[y * self.width + x]

    def contains(self, cell: Cell) -> bool:
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def to_world(self, cell: Cell) -> Point:
        """The centre of a cell, in metres."""
        x, y = cell
        return (
            self.origin_x + (x + 0.5) * self.resolution,
            self.origin_y + (y + 0.5) * self.resolution,
        )

    def to_cell(self, point: Point) -> Cell:
        return (
            math.floor((point[0] - self.origin_x) / self.resolution),
            math.floor((point[1] - self.origin_y) / self.resolution),
        )


@dataclass(frozen=True)
class Frontier:
    """One connected stretch of frontier, and the point to drive to for it."""

    goal: Point
    size_m: float
    cells: int


@dataclass(frozen=True)
class FrontierSettings:
    # Cartographer and slam_toolbox both publish probabilities. A cell at or
    # below free_max is floor; at or above occupied_min it is an obstacle.
    # In between is undecided, and counts as neither.
    #
    # 49 is "more likely free than not". Cartographer firms up floor slowly
    # (each miss moves a cell only a little), and while the robot stands
    # still it adds a scan only every few seconds: in the simulator on
    # 2026-12-16 floor seen a handful of times sat at 33-45, and with the
    # old 25 no edge of the map held a single goal. Nav2 treats anything
    # under 65 as free, so this is still stricter than the planner.
    free_max: int = 49
    occupied_min: int = 65
    # A goal must be at least this far from every obstacle cell, or Nav2 is
    # asked for a pose inside the inflation it will refuse anyway.
    clearance_m: float = 0.25
    # Shorter frontiers are speckle between scans, not a way into new space.
    min_size_m: float = 0.3

    def __post_init__(self) -> None:
        if not 0 <= self.free_max < self.occupied_min <= 100:
            raise ValueError("need 0 <= free_max < occupied_min <= 100")
        if not (math.isfinite(self.clearance_m) and self.clearance_m >= 0):
            raise ValueError("clearance_m must be finite and not negative")
        if not (math.isfinite(self.min_size_m) and self.min_size_m >= 0):
            raise ValueError("min_size_m must be finite and not negative")


def _is_free(grid: Grid, cell: Cell, settings: FrontierSettings) -> bool:
    return 0 <= grid.value(cell) <= settings.free_max


def _is_frontier_cell(grid: Grid, cell: Cell, settings: FrontierSettings) -> bool:
    """A seen cell that is not an obstacle, beside space never seen.

    Undecided cells count here, though never as somewhere to go. A mapper
    leaves the edge of what it has seen half-sure, so on Cartographer's maps
    every other cell along a diagonal edge is undecided. Counting only floor
    cells broke each edge into pieces too short to keep: in the simulator on
    2026-12-16 a room with a 10 m shadow behind a cabinet showed no frontier.
    """
    value = grid.value(cell)
    if value == UNKNOWN or value >= settings.occupied_min:
        return False
    x, y = cell
    for dx, dy in _FOUR:
        neighbour = (x + dx, y + dy)
        if grid.contains(neighbour) and grid.value(neighbour) == UNKNOWN:
            return True
    return False


def _has_clearance(
    grid: Grid, cell: Cell, radius: int, settings: FrontierSettings
) -> bool:
    x, y = cell
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy > radius * radius:
                continue
            neighbour = (x + dx, y + dy)
            if (
                grid.contains(neighbour)
                and grid.value(neighbour) >= settings.occupied_min
            ):
                return False
    return True


def find_frontiers(
    grid: Grid, settings: FrontierSettings = FrontierSettings()
) -> list[Frontier]:
    """Every frontier long enough to matter that has a clear point to drive to."""
    radius = math.ceil(settings.clearance_m / grid.resolution - 1e-9)
    seen = set()
    found = []
    for y in range(grid.height):
        for x in range(grid.width):
            start = (x, y)
            if start in seen or not _is_frontier_cell(grid, start, settings):
                continue
            # Eight-connected, so a diagonal frontier stays one frontier.
            cluster = []
            queue = deque([start])
            seen.add(start)
            while queue:
                cx, cy = queue.popleft()
                cluster.append((cx, cy))
                for dx, dy in _EIGHT:
                    neighbour = (cx + dx, cy + dy)
                    if (
                        neighbour not in seen
                        and grid.contains(neighbour)
                        and _is_frontier_cell(grid, neighbour, settings)
                    ):
                        seen.add(neighbour)
                        queue.append(neighbour)
            size_m = len(cluster) * grid.resolution
            if size_m < settings.min_size_m:
                continue
            # Only floor the map is sure of is a goal: never an undecided cell.
            clear = [
                c
                for c in cluster
                if _is_free(grid, c, settings)
                and _has_clearance(grid, c, radius, settings)
            ]
            if not clear:
                continue
            # The centroid itself may lie in unknown space or a wall, so the
            # goal is the clear frontier cell nearest to it.
            mx = sum(c[0] for c in cluster) / len(cluster)
            my = sum(c[1] for c in cluster) / len(cluster)
            best = min(clear, key=lambda c: ((c[0] - mx) ** 2 + (c[1] - my) ** 2, c))
            found.append(Frontier(grid.to_world(best), size_m, len(cluster)))
    return found


def inside(point: Point, polygon: Sequence[Point]) -> bool:
    """Ray casting. A polygon of fewer than three corners contains nothing."""
    if len(polygon) < 3:
        return False
    x, y = point
    result = False
    j = len(polygon) - 1
    for i in range(len(polygon)):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            result = not result
        j = i
    return result


@dataclass(frozen=True)
class ExploreSettings:
    frontier: FrontierSettings = FrontierSettings()
    # Metres of extra driving one metre of frontier is worth. 0 means always
    # go to the nearest frontier.
    gain_weight: float = 1.0
    # Goals closer together than this count as the same place.
    same_place_m: float = 0.5
    # Goals sent to one place before it is given up on, whatever came back:
    # a frontier that is still there after the robot reached it lies beyond
    # what the lidar can see, and would otherwise be driven to forever.
    max_attempts: int = 2
    # Seconds from the start; then exploration ends where it is.
    time_limit: float = 900.0
    # Seconds the map must go on showing no frontier before the room counts
    # as done. One look is not enough: the first maps a mapper publishes are
    # built from a scan or two and can be closed by accident. Run against the
    # simulator on 2026-12-16 with no settling, exploration "finished" on its
    # first look, before the robot had moved at all.
    settle_time: float = 10.0
    # ...and across this many different maps. Time alone is not enough: a
    # mapper may not publish again while the robot stands still, and ten
    # seconds of looking at one early map is still one look.
    settle_maps: int = 3
    # Optional keep-in polygon in the map frame. Frontiers outside it are
    # ignored, so the robot never chooses to go there. Empty means no limit.
    boundary: tuple[Point, ...] = ()

    def __post_init__(self) -> None:
        for name in ("gain_weight", "same_place_m", "time_limit", "settle_time"):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0):
                raise ValueError(f"{name} must be finite and not negative")
        if self.time_limit <= 0:
            raise ValueError("time_limit must be positive")
        if self.settle_maps < 1:
            raise ValueError("settle_maps must be at least 1")
        if self.max_attempts < 1:
            raise ValueError("max_attempts must be at least 1")
        if self.boundary and len(self.boundary) < 3:
            raise ValueError("a boundary needs at least three corners")


@dataclass(frozen=True)
class Goal:
    x: float
    y: float
    yaw: float


# Why exploration ended. Exact strings: the node publishes them.
DONE_NO_FRONTIERS = "map complete: no reachable frontier left"
DONE_TIME_LIMIT = "time limit reached"


class Exploration:
    """One exploration run: picks goals until it decides to stop.

    Once finished it stays finished. A stop is never undone from here: after
    an emergency stop, exploring again is a person's decision and a new run.
    """

    def __init__(self, settings: ExploreSettings, start_time: float) -> None:
        self.settings = settings
        self._start = start_time
        self._attempts: list[tuple[Point, int]] = []
        self._empty_since: float | None = None
        self._empty_maps = 0
        self._last_empty_map: Grid | None = None
        self.finished: str | None = None

    def stop(self, reason: str) -> None:
        if self.finished is None:
            self.finished = reason

    def attempts_at(self, point: Point) -> int:
        return sum(
            n
            for place, n in self._attempts
            if _near(place, point, self.settings.same_place_m)
        )

    def _record(self, point: Point) -> None:
        for i, (place, n) in enumerate(self._attempts):
            if _near(place, point, self.settings.same_place_m):
                self._attempts[i] = (place, n + 1)
                return
        self._attempts.append((point, 1))

    def candidates(self, grid: Grid) -> list[Frontier]:
        s = self.settings
        return [
            f
            for f in find_frontiers(grid, s.frontier)
            if self.attempts_at(f.goal) < s.max_attempts
            and (not s.boundary or inside(f.goal, s.boundary))
        ]

    def next_goal(self, grid: Grid, robot: Point, now: float) -> Goal | None:
        """The next place to drive to, or None for now.

        None with `finished` still None means no frontier is in sight yet:
        ask again with a newer map. The run ends only once that has lasted
        settle_time and settle_maps different maps (a new Grid object is a
        new map).
        """
        if self.finished is not None:
            return None
        if now - self._start >= self.settings.time_limit:
            self.stop(DONE_TIME_LIMIT)
            return None
        options = self.candidates(grid)
        if not options:
            if self._empty_since is None:
                self._empty_since = now
            if grid is not self._last_empty_map:
                self._last_empty_map = grid
                self._empty_maps += 1
            if (
                now - self._empty_since >= self.settings.settle_time
                and self._empty_maps >= self.settings.settle_maps
            ):
                self.stop(DONE_NO_FRONTIERS)
            return None
        self._empty_since = None
        self._empty_maps = 0
        self._last_empty_map = None
        weight = self.settings.gain_weight
        best = min(
            options,
            key=lambda f: (math.dist(robot, f.goal) - weight * f.size_m, f.goal),
        )
        self._record(best.goal)
        yaw = math.atan2(best.goal[1] - robot[1], best.goal[0] - robot[0])
        return Goal(best.goal[0], best.goal[1], yaw)

    def still_worth_it(self, grid: Grid, goal: Goal) -> bool:
        """False once the goal's frontier has been seen past while driving."""
        return any(
            _near(f.goal, (goal.x, goal.y), self.settings.same_place_m)
            for f in find_frontiers(grid, self.settings.frontier)
        )


def _near(a: Point, b: Point, radius: float) -> bool:
    return math.dist(a, b) <= radius


def boundary_from_flat(values: Sequence[float]) -> tuple[Point, ...]:
    """[x1, y1, x2, y2, ...] as a ROS parameter allows, into corners."""
    if len(values) % 2:
        raise ValueError("boundary needs an even number of values: x1, y1, x2, y2, ...")
    corners = tuple(
        (float(values[i]), float(values[i + 1])) for i in range(0, len(values), 2)
    )
    if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in corners):
        raise ValueError("boundary corners must be finite")
    return corners
