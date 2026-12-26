//! 2D point and obstacle types.

/// 2D point.
#[derive(Debug, Clone, Copy)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

impl Point2D {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// True if both coordinates are finite numbers.
    pub fn is_finite(&self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    pub fn distance_to(&self, other: &Point2D) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    pub fn lerp(&self, other: &Point2D, t: f64) -> Point2D {
        Point2D {
            x: self.x + t * (other.x - self.x),
            y: self.y + t * (other.y - self.y),
        }
    }
}

/// Obstacle types for 2D planning. Obstacles are closed: touching one counts.
///
/// An obstacle that cannot be checked (not finite, negative radius, or a
/// rectangle with `min` above `max`) is treated as covering everything.
#[derive(Debug, Clone)]
pub enum Obstacle {
    /// Circle obstacle (center, radius)
    Circle { center: Point2D, radius: f64 },
    /// Rectangle obstacle (min corner, max corner)
    Rect { min: Point2D, max: Point2D },
}

impl Obstacle {
    /// True if the numbers describe a real obstacle.
    pub fn is_valid(&self) -> bool {
        match self {
            Obstacle::Circle { center, radius } => {
                center.is_finite() && radius.is_finite() && *radius >= 0.0
            }
            Obstacle::Rect { min, max } => {
                min.is_finite() && max.is_finite() && min.x <= max.x && min.y <= max.y
            }
        }
    }

    /// Check if a point is inside or on the obstacle.
    pub fn contains(&self, p: &Point2D) -> bool {
        self.intersects_segment(p, p)
    }

    /// Check if a line segment touches or crosses the obstacle. Exact, up to
    /// rounding. Also true if the segment or obstacle cannot be checked.
    pub fn intersects_segment(&self, a: &Point2D, b: &Point2D) -> bool {
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        if !(self.is_valid() && a.is_finite() && b.is_finite())
            || !(dx.is_finite() && dy.is_finite())
        {
            return true;
        }
        match self {
            Obstacle::Circle { center, radius } => {
                // Distance from the center to the closest point of the segment.
                let len = dx.hypot(dy);
                let along = if len > 0.0 {
                    let t = (center.x - a.x) * (dx / len) + (center.y - a.y) * (dy / len);
                    (t / len).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let near = a.lerp(b, along);
                let d = center.distance_to(&near);
                d.is_nan() || d <= *radius
            }
            Obstacle::Rect { min, max } => {
                // Clip the segment's parameter range against both slabs.
                let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
                for (start, delta, from, to) in [(a.x, dx, min.x, max.x), (a.y, dy, min.y, max.y)] {
                    if delta == 0.0 {
                        if start < from || start > to {
                            return false;
                        }
                    } else {
                        let (t0, t1) = ((from - start) / delta, (to - start) / delta);
                        lo = lo.max(t0.min(t1));
                        hi = hi.min(t0.max(t1));
                    }
                }
                lo <= hi
            }
        }
    }
}

/// Check if a path (sequence of segments) is collision-free for a point robot.
/// Inflate the obstacles by your robot's radius first.
///
/// An empty path, a non-finite point or an invalid obstacle is never free.
pub fn path_collision_free(path: &[Point2D], obstacles: &[Obstacle]) -> bool {
    if path.is_empty()
        || !path.iter().all(Point2D::is_finite)
        || !obstacles.iter().all(Obstacle::is_valid)
    {
        return false;
    }
    let free = |a, b| !obstacles.iter().any(|o| o.intersects_segment(a, b));
    free(&path[0], &path[0]) && path.windows(2).all(|w| free(&w[0], &w[1]))
}
