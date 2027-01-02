# robo-motion-planning

Finds a robot a path around obstacles in 2D, three ways: A* on a grid, RRT (a random
tree) and potential fields. Also turns a path into a timed motion. Pure Rust, no
dependencies.

The crate is `robo-motion-planning`, the Rust name is `robo_motion_planning`, and the
repository is `motion-planning`.

```toml
[dependencies]
robo-motion-planning = "0.2"
```

## Quick start: A* on a grid

```rust
use robo_motion_planning::astar_path::{AStarPlanner, Cell, Grid};
use robo_motion_planning::Point2D;

// 6 cells wide, 4 high, each 0.5 m, with the corner of cell (0, 0) at the origin.
let mut grid = Grid::new(6, 4, 0.5, Point2D::new(0.0, 0.0)).unwrap();
for y in 1..4 {
    grid.set(3, y, Cell::Blocked); // a wall with a gap at y = 0
}

let planner = AStarPlanner::new(false); // false: no diagonal moves
let path = planner.plan(&grid, (1, 2), (5, 2)).expect("a way round");
assert_eq!(path.first(), Some(&(1, 2)));
assert_eq!(path.last(), Some(&(5, 2)));
assert_eq!(path.len(), 9); // 8 moves, and both ends are in the list

grid.set(3, 0, Cell::Blocked); // close the gap
assert!(planner.plan(&grid, (1, 2), (5, 2)).is_none());
```

Cells are `(x, y)` as `(usize, usize)`. `plan_world` takes and returns `Point2D`
instead, and `grid.add_obstacles(&[..])` blocks the cells that obstacles touch.

## Open space: RRT, then a timed motion

```rust
use robo_motion_planning::obstacle::path_collision_free;
use robo_motion_planning::rrt::{smooth_path, RrtConfig, RrtPlanner};
use robo_motion_planning::trajectory::trapezoidal_trajectory;
use robo_motion_planning::{Obstacle, Point2D};

let robot_radius = 0.3;
let obstacles = [
    // Grow each obstacle by the robot's radius: the planners move a point.
    Obstacle::Circle { center: Point2D::new(5.0, 5.0), radius: 1.0 + robot_radius },
];
let bounds = (0.0, 0.0, 10.0, 10.0); // min x, min y, max x, max y

let mut planner = RrtPlanner::new(RrtConfig::default());
let path = planner
    .plan(Point2D::new(1.0, 1.0), Point2D::new(9.0, 9.0), &obstacles, bounds)
    .expect("RRT is random: None means not found, not impossible");
let path = smooth_path(&path, &obstacles, 200);
assert!(path_collision_free(&path, &obstacles));

// Drive the first straight piece at up to 1.5 m/s, speeding up at 0.5 m/s2.
let motion = trapezoidal_trajectory(path[0], path[1], 1.5, 0.5).unwrap();
assert!(motion.duration() > 0.0);
```

## Which one to use

| Planner | Module | Good for | Watch for |
|---|---|---|---|
| A* | `astar_path` | the shortest path on a grid you already have | only as fine as the cells |
| RRT | `rrt` | open space without a grid | random; not the shortest; `None` may mean "try again" |
| Potential field | `potential` | smooth motion near few obstacles | can get stuck between obstacles and return `None` |

- **No false "clear".** Bad input, such as a circle with a negative radius or a point
  that is not a number, gives `None` or an error, never a path called free.
- **Diagonals.** With `AStarPlanner::new(true)`, a path never cuts a blocked corner.
- **Repeatable RRT.** Call `rrt::reset_seed(n)` first. All planners in the program share
  that generator, so this works only if nothing else is planning at the same time.

`cargo run --example around_a_wall` draws an A* path in the terminal.

See [CHANGELOG.md](CHANGELOG.md) for changes.

## License

MIT
