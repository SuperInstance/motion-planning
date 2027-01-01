//! A* path planning on a 2D grid.

use crate::obstacle::{Obstacle, Point2D};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Largest number of cells in a [`Grid`].
pub const MAX_CELLS: usize = 4_000_000;

/// Grid cell.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Cell {
    Free,
    Blocked,
}

/// 2D grid for A* planning.
pub struct Grid {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    pub origin: Point2D,
    cells: Vec<Cell>,
}

impl Grid {
    /// Create a new grid. Needs 1 to [`MAX_CELLS`] cells, a positive finite
    /// resolution and a finite origin.
    pub fn new(
        width: usize,
        height: usize,
        resolution: f64,
        origin: Point2D,
    ) -> Result<Self, String> {
        let cells = width
            .checked_mul(height)
            .filter(|&n| n > 0 && n <= MAX_CELLS)
            .ok_or_else(|| format!("grid must have 1 to {MAX_CELLS} cells"))?;
        if !(resolution.is_finite() && resolution > 0.0 && origin.is_finite()) {
            return Err("resolution must be positive and origin finite".to_string());
        }
        Ok(Self {
            width,
            height,
            resolution,
            origin,
            cells: vec![Cell::Free; cells],
        })
    }

    /// Get cell at grid coordinates. Off the grid is `Blocked`.
    pub fn get(&self, x: usize, y: usize) -> Cell {
        if x < self.width && y < self.height {
            self.cells
                .get(y * self.width + x)
                .copied()
                .unwrap_or(Cell::Blocked)
        } else {
            Cell::Blocked
        }
    }

    /// Set cell at grid coordinates.
    pub fn set(&mut self, x: usize, y: usize, cell: Cell) {
        if x < self.width && y < self.height {
            if let Some(c) = self.cells.get_mut(y * self.width + x) {
                *c = cell;
            }
        }
    }

    /// Convert world coordinates to grid coordinates. `None` if off the grid.
    pub fn world_to_grid(&self, p: &Point2D) -> Option<(usize, usize)> {
        let axis = |v: f64, origin: f64, n: usize| {
            let g = (v - origin) / self.resolution;
            // The far edge belongs to the last cell.
            (g >= 0.0 && g <= n as f64 && n > 0).then(|| (g as usize).min(n - 1))
        };
        Some((
            axis(p.x, self.origin.x, self.width)?,
            axis(p.y, self.origin.y, self.height)?,
        ))
    }

    /// Convert grid coordinates to world coordinates.
    pub fn grid_to_world(&self, gx: usize, gy: usize) -> Point2D {
        Point2D::new(
            self.origin.x + (gx as f64 + 0.5) * self.resolution,
            self.origin.y + (gy as f64 + 0.5) * self.resolution,
        )
    }

    /// Block every cell that an obstacle touches anywhere, not only at its
    /// center. An invalid obstacle blocks the whole grid.
    pub fn add_obstacles(&mut self, obstacles: &[Obstacle]) {
        for y in 0..self.height {
            for x in 0..self.width {
                let edge = |i: usize, origin: f64| origin + i as f64 * self.resolution;
                let min = Point2D::new(edge(x, self.origin.x), edge(y, self.origin.y));
                let max = Point2D::new(edge(x + 1, self.origin.x), edge(y + 1, self.origin.y));
                let touched = obstacles.iter().any(|obs| match obs {
                    _ if !obs.is_valid() => true,
                    Obstacle::Circle { center, radius } => {
                        let near = Point2D::new(
                            center.x.max(min.x).min(max.x),
                            center.y.max(min.y).min(max.y),
                        );
                        center.distance_to(&near) <= *radius
                    }
                    Obstacle::Rect { min: lo, max: hi } => {
                        lo.x <= max.x && hi.x >= min.x && lo.y <= max.y && hi.y >= min.y
                    }
                });
                if touched {
                    self.set(x, y, Cell::Blocked);
                }
            }
        }
    }

    /// Get 4-connected neighbors.
    pub fn neighbors4(&self, x: usize, y: usize) -> Vec<(usize, usize)> {
        let mut n = Vec::new();
        if x > 0 && self.get(x - 1, y) == Cell::Free {
            n.push((x - 1, y));
        }
        if x + 1 < self.width && self.get(x + 1, y) == Cell::Free {
            n.push((x + 1, y));
        }
        if y > 0 && self.get(x, y - 1) == Cell::Free {
            n.push((x, y - 1));
        }
        if y + 1 < self.height && self.get(x, y + 1) == Cell::Free {
            n.push((x, y + 1));
        }
        n
    }

    /// Get 8-connected neighbors. A diagonal step needs both cells beside it
    /// free, so it never cuts a blocked corner.
    pub fn neighbors8(&self, x: usize, y: usize) -> Vec<(usize, usize)> {
        let mut n = self.neighbors4(x, y);
        for (dx, dy) in [(-1, -1), (1, -1), (-1, 1), (1, 1)] {
            let (Some(nx), Some(ny)) = (x.checked_add_signed(dx), y.checked_add_signed(dy)) else {
                continue;
            };
            if [(nx, ny), (nx, y), (x, ny)]
                .iter()
                .all(|&(a, b)| self.get(a, b) == Cell::Free)
            {
                n.push((nx, ny));
            }
        }
        n
    }
}

/// A* planner.
pub struct AStarPlanner {
    pub allow_diagonal: bool,
}

impl AStarPlanner {
    pub fn new(allow_diagonal: bool) -> Self {
        Self { allow_diagonal }
    }

    /// Find a shortest path on the grid from start to goal (in grid
    /// coordinates). `None` if there is none, or either end is blocked or off
    /// the grid.
    pub fn plan(
        &self,
        grid: &Grid,
        start: (usize, usize),
        goal: (usize, usize),
    ) -> Option<Vec<(usize, usize)>> {
        if grid.get(start.0, start.1) == Cell::Blocked || grid.get(goal.0, goal.1) == Cell::Blocked
        {
            return None;
        }
        // `width` and `height` are public: reject a grid whose shape was changed.
        let total = grid.width.checked_mul(grid.height)?;
        if total != grid.cells.len() {
            return None;
        }

        let mut g_score = vec![f64::INFINITY; total];
        let mut came_from = vec![None; total];
        let mut closed = vec![false; total];

        let idx = |x: usize, y: usize| y * grid.width + x;
        let si = idx(start.0, start.1);
        g_score[si] = 0.0;

        // Min-heap on the estimated total cost, kept as the bits of a
        // non-negative float, which order the same way as the number.
        let mut open = BinaryHeap::from([Reverse((heuristic(start, goal).to_bits(), si))]);

        while let Some(Reverse((_, current))) = open.pop() {
            if closed[current] {
                continue;
            }
            let cx = current % grid.width;
            let cy = current / grid.width;

            if cx == goal.0 && cy == goal.1 {
                return Some(reconstruct(&came_from, current, grid.width));
            }
            closed[current] = true;

            let neighbors = if self.allow_diagonal {
                grid.neighbors8(cx, cy)
            } else {
                grid.neighbors4(cx, cy)
            };

            for (nx, ny) in neighbors {
                let ni = idx(nx, ny);
                if closed[ni] {
                    continue;
                }

                let move_cost = if nx != cx && ny != cy {
                    std::f64::consts::SQRT_2
                } else {
                    1.0
                };
                let tentative = g_score[current] + move_cost;

                if tentative < g_score[ni] {
                    came_from[ni] = Some(current);
                    g_score[ni] = tentative;
                    let f = tentative + heuristic((nx, ny), goal);
                    open.push(Reverse((f.to_bits(), ni)));
                }
            }
        }
        None
    }

    /// Plan in world coordinates. The path runs from `start` through cell
    /// centers to `goal`. `None` if either point is off the grid or there is no
    /// path.
    pub fn plan_world(&self, grid: &Grid, start: &Point2D, goal: &Point2D) -> Option<Vec<Point2D>> {
        let cells = self.plan(grid, grid.world_to_grid(start)?, grid.world_to_grid(goal)?)?;
        let mut path = vec![*start];
        path.extend(cells.iter().map(|&(x, y)| grid.grid_to_world(x, y)));
        path.push(*goal);
        path.dedup_by(|a, b| a.x == b.x && a.y == b.y);
        Some(path)
    }
}

fn heuristic(a: (usize, usize), b: (usize, usize)) -> f64 {
    let dx = (a.0 as f64 - b.0 as f64).abs();
    let dy = (a.1 as f64 - b.1 as f64).abs();
    dx.max(dy) + (std::f64::consts::SQRT_2 - 1.0) * dx.min(dy) // Octile distance
}

fn reconstruct(came_from: &[Option<usize>], current: usize, width: usize) -> Vec<(usize, usize)> {
    let mut path = vec![(current % width, current / width)];
    let mut c = current;
    while let Some(prev) = came_from[c] {
        path.push((prev % width, prev / width));
        c = prev;
    }
    path.reverse();
    path
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_astar_empty_grid() {
        let grid = Grid::new(10, 10, 1.0, Point2D::new(0.0, 0.0)).unwrap();
        let planner = AStarPlanner::new(false);
        let path = planner.plan(&grid, (0, 0), (9, 9));
        assert!(path.is_some());
        let p = path.unwrap();
        assert_eq!(p[0], (0, 0));
        assert_eq!(*p.last().unwrap(), (9, 9));
    }

    #[test]
    fn test_astar_with_wall() {
        let mut grid = Grid::new(10, 10, 1.0, Point2D::new(0.0, 0.0)).unwrap();
        // Horizontal wall
        for x in 0..9 {
            grid.set(x, 5, Cell::Blocked);
        }
        let planner = AStarPlanner::new(false);
        let path = planner.plan(&grid, (0, 0), (9, 9));
        assert!(path.is_some());
        // Path should go around wall
        let p = path.unwrap();
        for &(x, y) in &p {
            assert!(grid.get(x, y) == Cell::Free);
        }
    }

    #[test]
    fn test_astar_blocked_goal() {
        let mut grid = Grid::new(10, 10, 1.0, Point2D::new(0.0, 0.0)).unwrap();
        grid.set(9, 9, Cell::Blocked);
        let planner = AStarPlanner::new(false);
        let path = planner.plan(&grid, (0, 0), (9, 9));
        assert!(path.is_none());
    }

    #[test]
    fn test_astar_diagonal_shorter() {
        let grid = Grid::new(10, 10, 1.0, Point2D::new(0.0, 0.0)).unwrap();
        let planner4 = AStarPlanner::new(false);
        let planner8 = AStarPlanner::new(true);
        let p4 = planner4.plan(&grid, (0, 0), (5, 5)).unwrap();
        let p8 = planner8.plan(&grid, (0, 0), (5, 5)).unwrap();
        // Diagonal should be shorter
        assert!(p8.len() <= p4.len());
    }

    #[test]
    fn test_grid_obstacle_addition() {
        let mut grid = Grid::new(20, 20, 0.5, Point2D::new(0.0, 0.0)).unwrap();
        let obs = Obstacle::Circle {
            center: Point2D::new(5.0, 5.0),
            radius: 2.0,
        };
        grid.add_obstacles(&[obs]);
        // Center should be blocked
        let (cx, cy) = grid.world_to_grid(&Point2D::new(5.0, 5.0)).unwrap();
        assert_eq!(grid.get(cx, cy), Cell::Blocked);
    }

    #[test]
    fn test_astar_world_coordinates() {
        let grid = Grid::new(10, 10, 1.0, Point2D::new(0.0, 0.0)).unwrap();
        let planner = AStarPlanner::new(false);
        let path = planner.plan_world(&grid, &Point2D::new(0.5, 0.5), &Point2D::new(9.5, 9.5));
        assert!(path.is_some());
    }
}
