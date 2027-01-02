//! Asks three planners for a path through the same room.
//! The page calls `answer` through the three small functions at the bottom.
use robo_motion_planning::astar_path::{AStarPlanner, Cell, Grid};
use robo_motion_planning::obstacle::path_collision_free;
use robo_motion_planning::potential::{PotentialFieldConfig, PotentialFieldPlanner};
use robo_motion_planning::rrt::{reset_seed, smooth_path, RrtConfig, RrtPlanner};
use robo_motion_planning::{Obstacle, Point2D};
use serde_json::{json, Value};

/// The room, in cells one unit wide.
pub const WIDTH: usize = 20;
pub const HEIGHT: usize = 14;

fn centre((x, y): (usize, usize)) -> Point2D {
    Point2D::new(x as f64 + 0.5, y as f64 + 0.5)
}

fn length(path: &[Point2D]) -> f64 {
    path.windows(2).map(|w| w[0].distance_to(&w[1])).sum()
}

fn points(path: &[Point2D]) -> Value {
    path.iter().map(|p| json!([p.x, p.y])).collect()
}

/// The best path on the grid, from cell centre to cell centre.
fn a_star(walls: &[(usize, usize)], from: (usize, usize), to: (usize, usize)) -> Value {
    let found = Grid::new(WIDTH, HEIGHT, 1.0, Point2D::new(0.0, 0.0))
        .ok()
        .and_then(|mut grid| {
            for &(x, y) in walls {
                grid.set(x, y, Cell::Blocked);
            }
            AStarPlanner::new(true).plan(&grid, from, to)
        });
    let path: Option<Vec<Point2D>> = found.map(|cells| cells.into_iter().map(centre).collect());
    json!({"path": path.as_deref().map(points), "length": path.as_deref().map(length)})
}

/// A random tree grown from the start, then its path with the corners cut where that is safe.
fn random_tree(obstacles: &[Obstacle], from: Point2D, to: Point2D, seed: u64) -> Value {
    reset_seed(seed);
    let mut planner = RrtPlanner::new(RrtConfig::default());
    let room = (0.0, 0.0, WIDTH as f64, HEIGHT as f64);
    let path = planner
        .plan(from, to, obstacles, room)
        .map(|p| smooth_path(&p, obstacles, 300))
        .filter(|p| path_collision_free(p, obstacles));
    json!({"path": path.as_deref().map(points), "length": path.as_deref().map(length),
        "nodes": planner.node_count()})
}

/// Pulled by the goal, pushed by the walls.
fn potential_field(obstacles: &[Obstacle], from: Point2D, to: Point2D) -> Value {
    let planner = PotentialFieldPlanner::new(PotentialFieldConfig {
        k_rep: 0.3,
        influence_distance: 1.5,
        max_iterations: 3000,
        ..Default::default()
    });
    let path = planner.plan(from, to, obstacles);
    // A failed plan returns nothing, so follow the same forces to show where it came to rest.
    let trail = path.is_none().then(|| {
        let mut trail = vec![from];
        let mut at = from;
        for _ in 0..planner.config.max_iterations {
            let (x, y) = planner.total_force(&at, &to, obstacles);
            let size = x.hypot(y);
            if !size.is_finite() || size < 1e-9 {
                break;
            }
            let step = planner.config.step_size / size;
            let next = Point2D::new(at.x + x * step, at.y + y * step);
            if obstacles.iter().any(|o| o.intersects_segment(&at, &next)) {
                break;
            }
            at = next;
            trail.push(at);
        }
        trail
    });
    json!({"path": path.as_deref().map(points), "length": path.as_deref().map(length),
        "trail": trail.as_deref().map(points)})
}

/// `question` is `{"walls": [[x, y], ...], "from": [x, y], "to": [x, y], "seed": n}`.
pub fn answer(question: &Value) -> Value {
    let cell = |v: &Value| {
        let (x, y) = (v[0].as_u64()? as usize, v[1].as_u64()? as usize);
        (x < WIDTH && y < HEIGHT).then_some((x, y))
    };
    let (Some(from), Some(to)) = (cell(&question["from"]), cell(&question["to"])) else {
        return json!({"error": "the start and the goal must be inside the room"});
    };
    let walls: Vec<_> = question["walls"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(cell)
        .collect();
    let obstacles: Vec<_> = walls
        .iter()
        .map(|&(x, y)| Obstacle::Rect {
            min: Point2D::new(x as f64, y as f64),
            max: Point2D::new(x as f64 + 1.0, y as f64 + 1.0),
        })
        .collect();
    let seed = question["seed"].as_u64().unwrap_or(1);
    json!({
        "a_star": a_star(&walls, from, to),
        "random_tree": random_tree(&obstacles, centre(from), centre(to), seed),
        "potential_field": potential_field(&obstacles, centre(from), centre(to)),
    })
}

// How the page reaches `answer`: it asks for room, writes a question there as JSON, calls
// `run`, and reads back a length (four bytes, little-endian) followed by JSON.

/// Room for `len` bytes, to be handed to `run` with the same `len`.
#[no_mangle]
pub extern "C" fn room(len: usize) -> *mut u8 {
    Box::into_raw(vec![0u8; len].into_boxed_slice()).cast()
}

/// # Safety
/// `text` and `len` must come from one call of `room`, and are used up here.
#[no_mangle]
pub unsafe extern "C" fn run(text: *mut u8, len: usize) -> *mut u8 {
    let bytes = Box::from_raw(std::ptr::slice_from_raw_parts_mut(text, len));
    let question = serde_json::from_slice(&bytes).unwrap_or_default();
    let answer = answer(&question).to_string();
    let mut out = (answer.len() as u32).to_le_bytes().to_vec();
    out.extend_from_slice(answer.as_bytes());
    Box::into_raw(out.into_boxed_slice()).cast()
}

/// # Safety
/// `text` must come from `room` or `run`, and `len` must be its full length.
#[no_mangle]
pub unsafe extern "C" fn give_back(text: *mut u8, len: usize) {
    drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(text, len)));
}
