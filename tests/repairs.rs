use robo_motion_planning::{astar_path::*, obstacle::*, potential::*, rrt::*, trajectory::*};

fn p(x: f64, y: f64) -> Point2D {
    Point2D::new(x, y)
}
fn wall(x0: f64, x1: f64) -> Obstacle {
    Obstacle::Rect {
        min: p(x0, -50.0),
        max: p(x1, 50.0),
    }
}

#[test]
fn long_segment_through_small_circle_collides() {
    let c = Obstacle::Circle {
        center: p(47.0, 0.0),
        radius: 1.0,
    };
    assert!(c.intersects_segment(&p(0.0, 0.0), &p(100.0, 0.0)));
    assert!(!path_collision_free(&[p(0.0, 0.0), p(100.0, 0.0)], &[c]));
}

#[test]
fn what_cannot_be_checked_is_not_free() {
    assert!(!path_collision_free(&[], &[]));
    assert!(!path_collision_free(&[p(0.0, 0.0), p(f64::NAN, 0.0)], &[]));
    let bad = Obstacle::Circle {
        center: p(0.0, 0.0),
        radius: f64::NAN,
    };
    assert!(!path_collision_free(&[p(5.0, 5.0), p(6.0, 5.0)], &[bad]));
}

#[test]
fn rrt_does_not_jump_to_the_goal_through_a_wall() {
    let cfg = RrtConfig {
        step_size: 0.5,
        max_iterations: 2000,
        goal_bias: 0.3,
        goal_tolerance: 1.5,
    };
    let path = RrtPlanner::new(cfg).plan(
        p(0.0, 0.0),
        p(3.0, 0.0),
        &[wall(2.0, 2.2)],
        (-1.0, -1.0, 4.0, 1.0),
    );
    assert!(path.is_none(), "{path:?}");
}

#[test]
fn potential_field_does_not_step_over_a_wall() {
    let cfg = PotentialFieldConfig {
        k_rep: 0.0,
        step_size: 1.0,
        ..Default::default()
    };
    let path = PotentialFieldPlanner::new(cfg).plan(p(0.0, 0.0), p(3.0, 0.0), &[wall(1.4, 1.6)]);
    assert!(path.is_none(), "{path:?}");
}

#[test]
fn short_trapezoid_stops_at_the_goal() {
    let t = trapezoidal_trajectory(p(0.0, 0.0), p(1.0, 0.0), 10.0, 1.0).unwrap();
    let v = t.velocities();
    assert!(*v.last().unwrap() < 0.05, "{:?}", v.last());
    assert!(v.iter().all(|&v| v <= 1.0 + 1e-9));
}

#[test]
fn astar_does_not_cut_a_blocked_corner() {
    let mut g = Grid::new(2, 2, 1.0, p(0.0, 0.0)).unwrap();
    g.set(1, 0, Cell::Blocked);
    g.set(0, 1, Cell::Blocked);
    assert!(AStarPlanner::new(true).plan(&g, (0, 0), (1, 1)).is_none());
}

#[test]
fn thin_wall_between_cell_centres_blocks_the_grid() {
    let mut g = Grid::new(5, 1, 1.0, p(0.0, 0.0)).unwrap();
    g.add_obstacles(&[wall(1.9, 2.1)]);
    assert!(AStarPlanner::new(false).plan(&g, (0, 0), (4, 0)).is_none());
}

#[test]
fn cells_off_the_grid_are_blocked() {
    let g = Grid::new(3, 3, 1.0, p(0.0, 0.0)).unwrap();
    assert_eq!(g.get(3, 0), Cell::Blocked);
    assert!(AStarPlanner::new(false).plan(&g, (0, 0), (7, 7)).is_none());
}

#[test]
fn seed_zero_still_plans() {
    reset_seed(0);
    let cfg = RrtConfig {
        goal_bias: 0.0,
        ..Default::default()
    };
    let path = RrtPlanner::new(cfg).plan(p(0.0, 0.0), p(5.0, 5.0), &[], (-1.0, -1.0, 6.0, 6.0));
    reset_seed(12345);
    assert!(path.is_some());
}

fn rng(mut s: u64) -> impl FnMut() -> f64 {
    move || {
        s = s
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (s >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[test]
fn segment_test_agrees_with_dense_sampling() {
    let mut r = rng(3);
    for _ in 0..3000 {
        let mut q = || p(10.0 * r() - 5.0, 10.0 * r() - 5.0);
        let (a, b, c, d) = (q(), q(), q(), q());
        for o in [
            Obstacle::Circle {
                center: c,
                radius: 1.0 + d.x.abs() / 5.0,
            },
            Obstacle::Rect {
                min: p(c.x.min(d.x), c.y.min(d.y)),
                max: p(c.x.max(d.x), c.y.max(d.y)),
            },
        ] {
            let sampled = (0..=4000).any(|i| {
                let v = a.lerp(&b, i as f64 / 4000.0);
                match &o {
                    Obstacle::Circle { center, radius } => center.distance_to(&v) <= *radius,
                    Obstacle::Rect { min, max } => {
                        v.x >= min.x && v.x <= max.x && v.y >= min.y && v.y <= max.y
                    }
                }
            });
            let exact = o.intersects_segment(&a, &b);
            // Sampling can only miss grazes, never invent a hit.
            assert!(exact || !sampled, "{o:?} {a:?} {b:?}");
            if exact && !sampled {
                let grown = match o {
                    Obstacle::Circle { center, radius } => Obstacle::Circle {
                        center,
                        radius: radius - 0.01,
                    },
                    Obstacle::Rect { min, max } => Obstacle::Rect {
                        min: p(min.x + 0.01, min.y + 0.01),
                        max: p(max.x - 0.01, max.y - 0.01),
                    },
                };
                assert!(!grown.is_valid() || !grown.intersects_segment(&a, &b));
            }
        }
    }
}

#[test]
fn astar_is_shortest_and_its_world_path_is_free() {
    let mut r = rng(11);
    for case in 0..400 {
        let mut g = Grid::new(6, 5, 1.0, p(0.0, 0.0)).unwrap();
        let obs: Vec<Obstacle> = (0..3)
            .map(|_| Obstacle::Circle {
                center: p(6.0 * r(), 5.0 * r()),
                radius: 0.7 * r(),
            })
            .collect();
        g.add_obstacles(&obs);
        let diagonal = case % 2 == 0;
        // Slow method: relax every edge until nothing changes.
        let mut best = [[f64::INFINITY; 5]; 6];
        if g.get(0, 0) == Cell::Free {
            best[0][0] = 0.0;
        }
        for _ in 0..40 {
            for x in 0..6 {
                for y in 0..5 {
                    let n = if diagonal {
                        g.neighbors8(x, y)
                    } else {
                        g.neighbors4(x, y)
                    };
                    for (a, b) in n {
                        let c = best[x][y] + ((a as f64 - x as f64).hypot(b as f64 - y as f64));
                        best[a][b] = best[a][b].min(c);
                    }
                }
            }
        }
        let planner = AStarPlanner::new(diagonal);
        match planner.plan(&g, (0, 0), (5, 4)) {
            None => assert!(best[5][4].is_infinite()),
            Some(path) => {
                let cost: f64 = path
                    .windows(2)
                    .map(|w| (w[1].0 as f64 - w[0].0 as f64).hypot(w[1].1 as f64 - w[0].1 as f64))
                    .sum();
                assert!((cost - best[5][4]).abs() < 1e-9);
                let world = planner.plan_world(&g, &p(0.2, 0.9), &p(5.9, 4.1)).unwrap();
                assert!(path_collision_free(&world, &obs), "{world:?} {obs:?}");
            }
        }
    }
}

#[test]
fn potential_gradient_matches_the_force() {
    let planner = PotentialFieldPlanner::new(Default::default());
    let obs = [Obstacle::Circle {
        center: p(1.0, 1.0),
        radius: 0.5,
    }];
    let goal = p(4.0, 0.0);
    for q in [p(0.0, 0.0), p(3.5, 0.2), p(1.0, 2.0)] {
        let u = |x, y| planner.potential(&p(x, y), &goal, &obs);
        let h = 1e-6;
        let f = planner.total_force(&q, &goal, &obs);
        assert!((f.0 + (u(q.x + h, q.y) - u(q.x - h, q.y)) / (2.0 * h)).abs() < 1e-3);
        assert!((f.1 + (u(q.x, q.y + h) - u(q.x, q.y - h)) / (2.0 * h)).abs() < 1e-3);
    }
}

#[test]
fn bad_trajectory_input_is_an_error() {
    let t = linear_trajectory(p(0.0, 0.0), p(1.0, 0.0), 1.0, 4).unwrap();
    assert!(t.resample(0.0).is_err());
    assert!(t.resample(f64::NAN).is_err());
    assert!(linear_trajectory(p(0.0, 0.0), p(1.0, 0.0), 1.0, 0).is_err());
    assert!(trapezoidal_trajectory(p(0.0, 0.0), p(1.0, 0.0), 0.0, 1.0).is_err());
    let r = t.resample(0.3).unwrap();
    assert_eq!(r.points.last().unwrap().position.x, 1.0);
}
