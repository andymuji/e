from __future__ import annotations

import math
import random
import unittest

from robot_navigation.frontier import (
    DONE_NO_FRONTIERS,
    DONE_TIME_LIMIT,
    UNKNOWN,
    Exploration,
    ExploreSettings,
    FrontierSettings,
    Goal,
    Grid,
    boundary_from_flat,
    find_frontiers,
    inside,
)

RES = 0.1
CELL = {".": 0, "#": 100, "?": UNKNOWN, "~": 50}
# Small maps need a small clearance: one cell either side of the goal.
TIGHT = FrontierSettings(clearance_m=0.1, min_size_m=0.3)


def grid(*rows: str, origin=(0.0, 0.0)) -> Grid:
    """Draw a map: the FIRST string is y = 0, so the picture is upside down.

    . free   # wall   ? never seen   ~ undecided
    """
    width = len(rows[0])
    assert all(len(r) == width for r in rows), "rows must be the same length"
    data = [CELL[c] for row in rows for c in row]
    return Grid(width, len(rows), RES, origin[0], origin[1], data)


def explorer(**kwargs) -> Exploration:
    kwargs.setdefault("frontier", TIGHT)
    # Most tests judge one map at a time; SettlingTests covers the wait.
    kwargs.setdefault("settle_time", 0.0)
    kwargs.setdefault("settle_maps", 1)
    return Exploration(ExploreSettings(**kwargs), start_time=0.0)


CLOSED_ROWS = (
    "##########",
    "#........#",
    "#........#",
    "#........#",
    "#........#",
    "##########",
)
CLOSED_ROOM = grid(*CLOSED_ROWS)

# A room whose right-hand wall is missing: everything past it is unseen.
OPEN_RIGHT = grid(
    "#########???",
    "#........???",
    "#........???",
    "#........???",
    "#........???",
    "#########???",
)


class FindFrontierTests(unittest.TestCase):
    def test_a_closed_room_has_no_frontier(self) -> None:
        self.assertEqual(find_frontiers(CLOSED_ROOM, TIGHT), [])

    def test_the_open_side_is_one_frontier(self) -> None:
        frontiers = find_frontiers(OPEN_RIGHT, TIGHT)
        self.assertEqual(len(frontiers), 1)
        self.assertEqual(frontiers[0].cells, 4)
        self.assertAlmostEqual(frontiers[0].size_m, 0.4)
        # On the last free column, next to the unseen space.
        x, y = OPEN_RIGHT.to_cell(frontiers[0].goal)
        self.assertEqual(x, 8)
        self.assertIn(y, (2, 3))

    def test_the_goal_is_a_free_cell_next_to_unknown_space(self) -> None:
        for f in find_frontiers(OPEN_RIGHT, TIGHT):
            cell = OPEN_RIGHT.to_cell(f.goal)
            self.assertEqual(OPEN_RIGHT.value(cell), 0)
            x, y = cell
            self.assertEqual(OPEN_RIGHT.value((x + 1, y)), UNKNOWN)

    def test_a_gap_too_short_to_matter_is_ignored(self) -> None:
        speck = grid(
            "#######",
            "#.....#",
            "#.....?",
            "#.....#",
            "#######",
        )
        self.assertEqual(find_frontiers(speck, TIGHT), [])
        # The same gap counts once frontiers of one cell are allowed.
        one_cell = FrontierSettings(clearance_m=0.0, min_size_m=0.1)
        self.assertEqual(len(find_frontiers(speck, one_cell)), 1)

    def test_a_frontier_hugging_a_wall_gives_no_goal(self) -> None:
        # Every frontier cell touches the wall, so none has clearance.
        corridor = grid(
            "#######",
            "#.....?",
            "#######",
        )
        wide = FrontierSettings(clearance_m=0.1, min_size_m=0.1)
        self.assertEqual(find_frontiers(corridor, wide), [])

    def test_undecided_cells_are_neither_floor_nor_frontier(self) -> None:
        hazy = grid(
            "#########???",
            "#.......~???",
            "#.......~???",
            "#.......~???",
            "#.......~???",
            "#########???",
        )
        self.assertEqual(find_frontiers(hazy, TIGHT), [])

    def test_undecided_cells_join_a_frontier_but_are_never_its_goal(self) -> None:
        # Cartographer's edges alternate floor and undecided cells. Counted
        # alone, the floor cells here are four pieces of one cell each.
        ragged = grid(
            "##########?",
            "#.........?",
            "#........~?",
            "#.........?",
            "#........~?",
            "#.........?",
            "#........~?",
            "#.........?",
            "##########?",
        )
        frontiers = find_frontiers(ragged, TIGHT)
        self.assertEqual(len(frontiers), 1)
        self.assertEqual(frontiers[0].cells, 7)
        self.assertEqual(ragged.value(ragged.to_cell(frontiers[0].goal)), 0)

    def test_a_diagonal_frontier_stays_one_frontier(self) -> None:
        stairs = grid(
            "........?",
            ".......??",
            "......???",
            ".....????",
            "....?????",
            "...??????",
        )
        loose = FrontierSettings(clearance_m=0.0, min_size_m=0.1)
        self.assertEqual(len(find_frontiers(stairs, loose)), 1)

    def test_goals_are_in_world_metres_from_the_origin(self) -> None:
        shifted = grid(
            "#########???",
            "#........???",
            "#........???",
            "#........???",
            "#........???",
            "#########???",
            origin=(-2.0, 3.0),
        )
        (f,) = find_frontiers(shifted, TIGHT)
        x, y = f.goal
        self.assertAlmostEqual(x, -2.0 + 8.5 * RES)
        self.assertTrue(3.0 + 2.5 * RES - 1e-9 <= y <= 3.0 + 3.5 * RES + 1e-9)

    def test_random_maps_only_give_goals_on_clear_frontier_cells(self) -> None:
        rng = random.Random(7)
        settings = FrontierSettings(clearance_m=0.1, min_size_m=0.1)
        for _ in range(200):
            w, h = rng.randint(3, 12), rng.randint(3, 12)
            data = [rng.choice((0, 0, 0, 100, UNKNOWN, 50)) for _ in range(w * h)]
            g = Grid(w, h, RES, 0.0, 0.0, data)
            for f in find_frontiers(g, settings):
                x, y = g.to_cell(f.goal)
                self.assertTrue(g.contains((x, y)))
                self.assertLessEqual(0, g.value((x, y)))
                self.assertLessEqual(g.value((x, y)), settings.free_max)
                neighbours = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
                self.assertTrue(
                    any(g.contains(n) and g.value(n) == UNKNOWN for n in neighbours)
                )
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        n = (x + dx, y + dy)
                        if dx * dx + dy * dy <= 1 and g.contains(n):
                            self.assertLess(g.value(n), settings.occupied_min)


class ExplorationTests(unittest.TestCase):
    def test_a_closed_room_finishes_at_once(self) -> None:
        run = explorer()
        self.assertIsNone(run.next_goal(CLOSED_ROOM, (0.5, 0.3), now=1.0))
        self.assertEqual(run.finished, DONE_NO_FRONTIERS)

    def test_it_drives_to_the_open_side_facing_it(self) -> None:
        run = explorer()
        goal = run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=1.0)
        self.assertIsInstance(goal, Goal)
        self.assertAlmostEqual(goal.x, 0.85)
        self.assertAlmostEqual(goal.yaw, math.atan2(goal.y - 0.25, goal.x - 0.15))
        self.assertIsNone(run.finished)

    def test_a_place_is_given_up_after_its_attempts(self) -> None:
        # Whether Nav2 got there or not: a frontier still there after a visit
        # lies beyond what the lidar can see, and would be visited forever.
        run = explorer(max_attempts=2)
        robot = (0.15, 0.25)
        self.assertIsNotNone(run.next_goal(OPEN_RIGHT, robot, now=1.0))
        self.assertIsNotNone(run.next_goal(OPEN_RIGHT, robot, now=2.0))
        self.assertIsNone(run.next_goal(OPEN_RIGHT, robot, now=3.0))
        self.assertEqual(run.finished, DONE_NO_FRONTIERS)

    def test_the_nearer_of_two_equal_frontiers_wins(self) -> None:
        both_sides = grid(
            "???########???",
            "???........???",
            "???........???",
            "???........???",
            "???........???",
            "???########???",
        )
        left = explorer().next_goal(both_sides, (0.45, 0.25), now=0.0)
        right = explorer().next_goal(both_sides, (0.95, 0.25), now=0.0)
        self.assertLess(left.x, 0.7)
        self.assertGreater(right.x, 0.7)

    def test_a_longer_frontier_is_worth_a_longer_drive(self) -> None:
        # Left opening 4 cells, right opening 2 cells but nearer.
        lopsided = grid(
            "###########",
            "?.........#",
            "?.........#",
            "?.........?",
            "?.........?",
            "###########",
        )
        wide = FrontierSettings(clearance_m=0.0, min_size_m=0.1)
        robot = (0.75, 0.35)
        nearest = explorer(frontier=wide, gain_weight=0.0).next_goal(lopsided, robot, 0.0)
        greedy = explorer(frontier=wide, gain_weight=5.0).next_goal(lopsided, robot, 0.0)
        self.assertGreater(nearest.x, 0.5)
        self.assertLess(greedy.x, 0.5)

    def test_frontiers_outside_the_boundary_are_never_chosen(self) -> None:
        fence = ((0.0, 0.0), (0.7, 0.0), (0.7, 0.6), (0.0, 0.6))
        run = explorer(boundary=fence)
        self.assertIsNone(run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=0.0))
        self.assertEqual(run.finished, DONE_NO_FRONTIERS)

    def test_the_time_limit_ends_the_run(self) -> None:
        run = explorer(time_limit=60.0)
        self.assertIsNotNone(run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=59.0))
        self.assertIsNone(run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=60.0))
        self.assertEqual(run.finished, DONE_TIME_LIMIT)

    def test_a_stop_is_final_and_keeps_its_first_reason(self) -> None:
        run = explorer()
        run.stop("emergency stop latched")
        run.stop("something later")
        self.assertEqual(run.finished, "emergency stop latched")
        self.assertIsNone(run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=1.0))
        self.assertEqual(run.finished, "emergency stop latched")

    def test_a_goal_stops_being_worth_it_once_seen_past(self) -> None:
        run = explorer()
        goal = run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=0.0)
        self.assertTrue(run.still_worth_it(OPEN_RIGHT, goal))
        self.assertFalse(run.still_worth_it(CLOSED_ROOM, goal))


class SettlingTests(unittest.TestCase):
    """The room is done only after settle_time AND settle_maps empty maps."""

    @staticmethod
    def closed() -> Grid:
        # A new object each call: the explorer counts maps by identity, as
        # the node builds a new Grid for every message.
        return grid(*CLOSED_ROWS)

    def exploration(self, **kwargs) -> Exploration:
        return explorer(settle_time=10.0, settle_maps=3, **kwargs)

    def test_one_empty_look_is_not_the_end(self) -> None:
        run = self.exploration()
        self.assertIsNone(run.next_goal(self.closed(), (0.5, 0.3), now=1.0))
        self.assertIsNone(run.finished)

    def test_a_frontier_that_appears_while_settling_is_driven_to(self) -> None:
        # The simulator's first map was closed by accident; the next was not.
        run = self.exploration()
        run.next_goal(self.closed(), (0.5, 0.3), now=1.0)
        self.assertIsInstance(run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=5.0), Goal)
        self.assertIsNone(run.finished)

    def test_the_same_map_for_a_long_time_is_still_one_look(self) -> None:
        run = self.exploration()
        same = self.closed()
        for now in range(0, 120, 1):
            run.next_goal(same, (0.5, 0.3), now=float(now))
        self.assertIsNone(run.finished)

    def test_enough_maps_too_soon_is_not_the_end(self) -> None:
        run = self.exploration()
        for now in (0.0, 1.0, 2.0, 3.0):
            run.next_goal(self.closed(), (0.5, 0.3), now=now)
        self.assertIsNone(run.finished)

    def test_it_ends_after_enough_maps_and_enough_time(self) -> None:
        run = self.exploration()
        run.next_goal(self.closed(), (0.5, 0.3), now=0.0)
        run.next_goal(self.closed(), (0.5, 0.3), now=5.0)
        run.next_goal(self.closed(), (0.5, 0.3), now=9.9)
        self.assertIsNone(run.finished)
        run.next_goal(self.closed(), (0.5, 0.3), now=10.0)
        self.assertEqual(run.finished, DONE_NO_FRONTIERS)

    def test_the_count_starts_again_after_a_frontier(self) -> None:
        run = self.exploration()
        run.next_goal(self.closed(), (0.5, 0.3), now=0.0)
        run.next_goal(self.closed(), (0.5, 0.3), now=5.0)
        run.next_goal(OPEN_RIGHT, (0.15, 0.25), now=8.0)
        run.next_goal(self.closed(), (0.5, 0.3), now=9.0)
        run.next_goal(self.closed(), (0.5, 0.3), now=19.0)
        self.assertIsNone(run.finished)
        run.next_goal(self.closed(), (0.5, 0.3), now=20.0)
        self.assertEqual(run.finished, DONE_NO_FRONTIERS)

    def test_the_real_defaults_wait(self) -> None:
        settings = ExploreSettings()
        self.assertGreater(settings.settle_time, 0.0)
        self.assertGreater(settings.settle_maps, 1)

    def test_bad_waits_are_refused(self) -> None:
        with self.assertRaises(ValueError):
            ExploreSettings(settle_time=-1.0)
        with self.assertRaises(ValueError):
            ExploreSettings(settle_maps=0)


class InputTests(unittest.TestCase):
    def test_bad_grids_are_refused(self) -> None:
        with self.assertRaises(ValueError):
            Grid(2, 2, RES, 0.0, 0.0, [0, 0, 0])
        with self.assertRaises(ValueError):
            Grid(2, 2, 0.0, 0.0, 0.0, [0] * 4)
        with self.assertRaises(ValueError):
            Grid(2, 2, RES, math.nan, 0.0, [0] * 4)
        with self.assertRaises(ValueError):
            Grid(0, 2, RES, 0.0, 0.0, [])

    def test_bad_settings_are_refused(self) -> None:
        with self.assertRaises(ValueError):
            FrontierSettings(free_max=70, occupied_min=65)
        with self.assertRaises(ValueError):
            ExploreSettings(max_attempts=0)
        with self.assertRaises(ValueError):
            ExploreSettings(time_limit=0.0)
        with self.assertRaises(ValueError):
            ExploreSettings(boundary=((0.0, 0.0), (1.0, 0.0)))

    def test_a_flat_boundary_becomes_corners(self) -> None:
        self.assertEqual(
            boundary_from_flat([0, 0, 2, 0, 2, 1]),
            ((0.0, 0.0), (2.0, 0.0), (2.0, 1.0)),
        )
        with self.assertRaises(ValueError):
            boundary_from_flat([0, 0, 2])
        with self.assertRaises(ValueError):
            boundary_from_flat([0, 0, 2, math.inf, 1, 1])

    def test_inside(self) -> None:
        square = ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0))
        self.assertTrue(inside((0.5, 0.5), square))
        self.assertFalse(inside((1.5, 0.5), square))
        self.assertFalse(inside((0.5, 0.5), square[:2]))


if __name__ == "__main__":
    unittest.main()
