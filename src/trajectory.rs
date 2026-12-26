//! Trajectory generation and smoothing.

use crate::obstacle::Point2D;

/// Trajectory point with position and time.
#[derive(Debug, Clone)]
pub struct TrajectoryPoint {
    pub position: Point2D,
    pub time: f64,
}

/// A trajectory is a sequence of timed points.
#[derive(Debug, Clone, Default)]
pub struct Trajectory {
    pub points: Vec<TrajectoryPoint>,
}

impl Trajectory {
    pub fn new() -> Self {
        Self { points: Vec::new() }
    }

    /// Add a point to the trajectory.
    pub fn add_point(&mut self, position: Point2D, time: f64) {
        self.points.push(TrajectoryPoint { position, time });
    }

    /// Total duration.
    pub fn duration(&self) -> f64 {
        if self.points.len() < 2 {
            return 0.0;
        }
        self.points.last().unwrap().time - self.points.first().unwrap().time
    }

    /// Total path length.
    pub fn length(&self) -> f64 {
        let mut len = 0.0;
        for w in self.points.windows(2) {
            len += w[0].position.distance_to(&w[1].position);
        }
        len
    }

    /// Interpolate position at given time.
    pub fn interpolate(&self, t: f64) -> Option<Point2D> {
        if self.points.is_empty() {
            return None;
        }
        if t <= self.points[0].time {
            return Some(self.points[0].position);
        }
        if t >= self.points.last().unwrap().time {
            return Some(self.points.last().unwrap().position);
        }

        for w in self.points.windows(2) {
            if t >= w[0].time && t <= w[1].time {
                let dt = w[1].time - w[0].time;
                if dt < 1e-12 {
                    return Some(w[0].position);
                }
                let alpha = (t - w[0].time) / dt;
                return Some(w[0].position.lerp(&w[1].position, alpha));
            }
        }
        None
    }

    /// Compute velocity at each segment (approximate).
    pub fn velocities(&self) -> Vec<f64> {
        let mut vels = Vec::new();
        for w in self.points.windows(2) {
            let dt = w[1].time - w[0].time;
            if dt > 1e-12 {
                vels.push(w[0].position.distance_to(&w[1].position) / dt);
            }
        }
        vels
    }

    /// Resample trajectory at uniform time intervals. The last point is always
    /// kept. Straight lines between the new points can cut corners of the old
    /// path: check the result again with `path_collision_free`.
    pub fn resample(&self, dt: f64) -> Result<Trajectory, String> {
        let (Some(first), Some(last)) = (self.points.first(), self.points.last()) else {
            return Ok(Trajectory::new());
        };
        let ordered = self.points.windows(2).all(|w| w[0].time <= w[1].time);
        if !ordered || !self.points.iter().all(|p| p.time.is_finite()) {
            return Err("times must be finite and not decrease".to_string());
        }
        let count = (last.time - first.time) / dt;
        if !(dt > 0.0 && count.is_finite() && count <= MAX_POINTS as f64) {
            return Err(format!(
                "dt must be positive and give at most {MAX_POINTS} points"
            ));
        }
        let mut resampled = Trajectory::new();
        for i in 0..=count as usize {
            let t = first.time + i as f64 * dt;
            if let Some(p) = self.interpolate(t) {
                resampled.add_point(p, t);
            }
        }
        if resampled.points.last().is_none_or(|p| p.time < last.time) {
            resampled.add_point(last.position, last.time);
        }
        Ok(resampled)
    }
}

/// Largest number of points these functions generate.
pub const MAX_POINTS: usize = 1_000_000;

/// Generate a linear trajectory between two points.
pub fn linear_trajectory(
    start: Point2D,
    end: Point2D,
    duration: f64,
    steps: usize,
) -> Result<Trajectory, String> {
    if !(start.is_finite() && end.is_finite() && duration.is_finite() && duration >= 0.0) {
        return Err("points must be finite and duration not negative".to_string());
    }
    if steps == 0 || steps > MAX_POINTS {
        return Err(format!("steps must be from 1 to {MAX_POINTS}"));
    }
    let mut traj = Trajectory::new();
    for i in 0..=steps {
        let t = i as f64 / steps as f64;
        traj.add_point(start.lerp(&end, t), t * duration);
    }
    Ok(traj)
}

/// Generate a trapezoidal velocity profile trajectory. A move too short to
/// reach `max_vel` gets a triangular profile.
pub fn trapezoidal_trajectory(
    start: Point2D,
    end: Point2D,
    max_vel: f64,
    accel: f64,
) -> Result<Trajectory, String> {
    let positive = |v: f64| v.is_finite() && v > 0.0;
    let dist = start.distance_to(&end);
    if !(start.is_finite() && end.is_finite() && dist.is_finite()) {
        return Err("points must be finite".to_string());
    }
    if !positive(max_vel) || !positive(accel) {
        return Err("max_vel and accel must be positive".to_string());
    }
    let mut traj = Trajectory::new();
    if dist == 0.0 {
        traj.add_point(start, 0.0);
        return Ok(traj);
    }

    // Peak speed actually reached, and the time spent speeding up.
    let peak = max_vel.min(accel.sqrt() * dist.sqrt());
    let t_accel = peak / accel;
    let t_cruise = (dist / peak - t_accel).max(0.0);
    let t_total = 2.0 * t_accel + t_cruise;
    if !positive(t_total) {
        return Err("the move cannot be timed with these limits".to_string());
    }

    let steps = 100;
    for i in 0..=steps {
        let t = (i as f64 / steps as f64) * t_total;
        let d = if t <= t_accel {
            0.5 * accel * t * t
        } else if t <= t_accel + t_cruise {
            peak * (t - 0.5 * t_accel)
        } else {
            let left = t_total - t;
            dist - 0.5 * accel * left * left
        };
        let s = if i == steps {
            1.0
        } else {
            (d / dist).clamp(0.0, 1.0)
        };
        traj.add_point(start.lerp(&end, s), t);
    }
    Ok(traj)
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_linear_trajectory() {
        let traj =
            linear_trajectory(Point2D::new(0.0, 0.0), Point2D::new(10.0, 0.0), 5.0, 10).unwrap();
        assert_eq!(traj.points.len(), 11);
        assert!((traj.duration() - 5.0).abs() < 1e-9);
        assert!((traj.length() - 10.0).abs() < 1e-9);
    }

    #[test]
    fn test_interpolation() {
        let traj =
            linear_trajectory(Point2D::new(0.0, 0.0), Point2D::new(10.0, 0.0), 10.0, 2).unwrap();
        let mid = traj.interpolate(5.0).unwrap();
        assert!((mid.x - 5.0).abs() < 1e-9);
    }

    #[test]
    fn test_velocities() {
        let traj =
            linear_trajectory(Point2D::new(0.0, 0.0), Point2D::new(10.0, 0.0), 5.0, 5).unwrap();
        let vels = traj.velocities();
        // All velocities should be 2.0 (10/5)
        for v in &vels {
            assert!((v - 2.0).abs() < 0.1, "v={}", v);
        }
    }

    #[test]
    fn test_resample() {
        let traj =
            linear_trajectory(Point2D::new(0.0, 0.0), Point2D::new(10.0, 0.0), 10.0, 100).unwrap();
        let resampled = traj.resample(1.0).unwrap();
        assert!(resampled.points.len() >= 10);
    }

    #[test]
    fn test_trapezoidal_trajectory() {
        let traj =
            trapezoidal_trajectory(Point2D::new(0.0, 0.0), Point2D::new(10.0, 0.0), 5.0, 10.0)
                .unwrap();
        assert!(traj.points.len() > 2);
        // First and last points should be near start/end
        assert!(traj.points.first().unwrap().position.x.abs() < 1.0);
        assert!((traj.points.last().unwrap().position.x - 10.0).abs() < 2.0);
    }
}
