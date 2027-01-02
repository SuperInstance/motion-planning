# motion-planning

Motion planning algorithms for 2D robotics: RRT, potential fields, and A* path planning. Pure Rust, no external dependencies.

## Features

- **RRT**: Rapidly-exploring Random Trees with goal bias, path smoothing
- **Potential Fields**: Attractive/repulsive force-based planning with gradient descent
- **A\***: Grid-based optimal pathfinding with 4-connected or 8-connected neighbors, without cutting blocked corners
- **Trajectories**: Linear and trapezoidal velocity profile generation, interpolation, resampling
- **Obstacles**: Circle and rectangle obstacle types with exact segment collision checking

The planners treat the robot as a point. Grow the obstacles by its radius first. A path that cannot be checked is never reported as free.

## Version history

See CHANGELOG.md and crates.io.

The [demo](demo/) is a page where you draw walls and compare the three planners, and a short
program to copy.

## License

MIT
