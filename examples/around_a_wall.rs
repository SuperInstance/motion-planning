//! Draw an A* path around a wall. Run with `cargo run --example around_a_wall`.
use robo_motion_planning::astar_path::{AStarPlanner, Cell, Grid};
use robo_motion_planning::Point2D;

fn main() -> Result<(), String> {
    let (width, height) = (16, 8);
    let mut grid = Grid::new(width, height, 1.0, Point2D::new(0.0, 0.0))?;
    for y in 0..6 {
        grid.set(7, y, Cell::Blocked);
    }
    let path = AStarPlanner::new(true)
        .plan(&grid, (1, 1), (14, 1))
        .ok_or("no path")?;
    for y in 0..height {
        let row: String = (0..width)
            .map(|x| match (path.contains(&(x, y)), grid.get(x, y)) {
                (true, _) => '*',
                (_, Cell::Blocked) => '#',
                _ => '.',
            })
            .collect();
        println!("{row}");
    }
    println!("{} cells", path.len());
    Ok(())
}
