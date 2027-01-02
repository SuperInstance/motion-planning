//! # motion-planning
//!
//! Motion planning algorithms for robotics: RRT, potential fields, A* in 2D.
//! Pure Rust, no external dependencies.

pub mod astar_path;
pub mod obstacle;
pub mod potential;
pub mod rrt;
pub mod trajectory;

pub use obstacle::{Obstacle, Point2D};

/// Compiles and runs the README's examples as tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeExamples;
