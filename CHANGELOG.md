# Changelog

## 0.2.0

- Segment collision checks are exact. They sampled 21 points and could pass through obstacles.
- RRT checks its final hop to the goal. Potential fields check every step.
- A* grids block every cell an obstacle touches, and diagonals no longer cut blocked corners.
- Invalid or non-finite input, and empty paths, are never reported as free.
- Short trapezoidal moves now slow down before the goal.
- `Grid::new`, `linear_trajectory`, `trapezoidal_trajectory` and `resample` return `Result`;
  `world_to_grid` returns `Option`. Sizes and iteration counts are limited.
- `plan_world` starts and ends at the points you give.
- Removed a `static mut` random seed.
