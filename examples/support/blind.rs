//! Where someone the laser cannot see may come from: the edges of what is
//! hidden (behind pillars, walls' corners, people), as forecast people
//! who may be there, walking out at a person's pace.
//!
//! The laser's beams sweep what is seen; a free map cell within `range_m`
//! that no beam crossed is hidden. Where the hidden area is deep enough
//! for a person to stand in it unseen (no seen cell within `body_m`),
//! each stretch of its edge facing the seen area gets one possible person,
//! at its point nearest the robot. That person is there with probability
//! `p`, and walks out at `speed_mps` in any direction the map leaves open
//! for `run_m` (one forecast mode each; with probability `1 - p` nobody is
//! there).

use glam::DVec3;
use robot_stack::foresight::{AgentForecast, TimedState, TrajectoryMode};
use robot_stack::navigation::VoxelGrid;

/// What to assume about the unseen (`--blind-speed`, `--blind-p`,
/// `--blind-range`, `--blind-run`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Blind {
    /// A hidden person's walking speed (m/s); 0: off.
    pub(crate) speed_mps: f64,
    /// How likely someone is behind each edge.
    pub(crate) p: f64,
    /// How far from the robot the hidden is looked for (m).
    pub(crate) range_m: f64,
    /// How far into the hidden a person's centre must be to be unseen (m).
    pub(crate) body_m: f64,
    /// How far a way out must stay open for a hidden person to take it
    /// (m): people walk out along corridors, not into a pillar 0.5 m on;
    /// 0.4 m (the least, as before) lets them take any open way.
    pub(crate) run_m: f64,
}

/// Directions a hidden person may walk out in.
const DIRECTIONS: usize = 8;

/// The possible hidden people for a robot at `o` whose laser's beams
/// (from angle -pi, evenly round) ended at `ranges` (m); `known_free`
/// says which of the map's cells are known to be free (row-major, as the
/// grid's cells); `tracked` are where people already are (no one is
/// assumed hidden right behind them).
#[allow(clippy::too_many_arguments)]
pub(crate) fn hidden_people(
    grid: &VoxelGrid,
    known_free: &[bool],
    z: f64,
    o: DVec3,
    ranges: &[f64],
    tracked: &[DVec3],
    t: f64,
    radius_m: f64,
    blind: &Blind,
    first_id: u64,
) -> Vec<AgentForecast> {
    if blind.speed_mps <= 0.0 || blind.p <= 0.0 || ranges.is_empty() {
        return Vec::new();
    }
    let res = grid.resolution_m();
    let [w, h, _] = grid.dims();
    let origin = grid.origin_m();
    let n = (blind.range_m / res).ceil() as i64 + 1;
    let (ci, cj) = (
        ((o.x - origin.x) / res).floor() as i64,
        ((o.y - origin.y) / res).floor() as i64,
    );
    // The window round the robot, (2n+1) cells a side.
    let side = (2 * n + 1) as usize;
    let at = |i: i64, j: i64| -> Option<usize> {
        let (li, lj) = (i - ci + n, j - cj + n);
        (li >= 0 && lj >= 0 && (li as usize) < side && (lj as usize) < side)
            .then(|| lj as usize * side + li as usize)
    };
    let free = |i: i64, j: i64| -> bool {
        i >= 0
            && j >= 0
            && (i as usize) < w
            && (j as usize) < h
            && known_free[j as usize * w + i as usize]
            && !grid.is_occupied_cell([i as usize, j as usize, 0])
    };
    let cell_of = |x: f64, y: f64| {
        (
            ((x - origin.x) / res).floor() as i64,
            ((y - origin.y) / res).floor() as i64,
        )
    };
    let free_at = |x: f64, y: f64| {
        let (i, j) = cell_of(x, y);
        free(i, j)
    };
    // Seen: every cell a beam crossed before its return.
    let mut seen = vec![false; side * side];
    let beams = ranges.len();
    for (k, &r) in ranges.iter().enumerate() {
        let a = -std::f64::consts::PI + std::f64::consts::TAU * k as f64 / beams as f64;
        let (c, s) = (a.cos(), a.sin());
        let reach = r.min(blind.range_m);
        let mut d = 0.0;
        while d <= reach {
            let (i, j) = cell_of(o.x + c * d, o.y + s * d);
            if let Some(x) = at(i, j) {
                seen[x] = true;
            }
            d += res * 0.5;
        }
    }
    // Hidden: free, within range, not seen. Deep: no seen cell within the
    // body's reach.
    let within = |i: i64, j: i64| {
        let (dx, dy) = ((i - ci) as f64 * res, (j - cj) as f64 * res);
        dx.hypot(dy) <= blind.range_m - res
    };
    let hidden = |i: i64, j: i64| within(i, j) && free(i, j) && at(i, j).is_some_and(|x| !seen[x]);
    let b = (blind.body_m / res).ceil() as i64;
    let deep = |i: i64, j: i64| {
        hidden(i, j)
            && (-b..=b).all(|di| {
                (-b..=b).all(|dj| {
                    di * di + dj * dj > b * b || at(i + di, j + dj).is_none_or(|x| !seen[x])
                })
            })
    };
    // The deep cells' edge: a deep cell next to a free cell that is not
    // deep (towards the seen).
    let mut edge = vec![false; side * side];
    for j in cj - n..=cj + n {
        for i in ci - n..=ci + n {
            if deep(i, j)
                && [(1, 0), (-1, 0), (0, 1), (0, -1)].iter().any(|&(di, dj)| {
                    within(i + di, j + dj) && free(i + di, j + dj) && !deep(i + di, j + dj)
                })
            {
                edge[at(i, j).expect("in the window")] = true;
            }
        }
    }
    // Each stretch of edge (8-connected): one possible person, at its
    // cell nearest the robot.
    let mut done = vec![false; side * side];
    let mut people = Vec::new();
    for j0 in cj - n..=cj + n {
        for i0 in ci - n..=ci + n {
            let x0 = at(i0, j0).expect("in the window");
            if !edge[x0] || done[x0] {
                continue;
            }
            let mut stack = vec![(i0, j0)];
            done[x0] = true;
            let mut best = (f64::INFINITY, DVec3::ZERO);
            let mut size = 0;
            while let Some((i, j)) = stack.pop() {
                size += 1;
                let c = grid.cell_center([i as usize, j as usize, 0]);
                let d = c.truncate().distance(o.truncate());
                if d < best.0 {
                    best = (d, DVec3::new(c.x, c.y, z));
                }
                for di in -1..=1 {
                    for dj in -1..=1 {
                        if let Some(x) = at(i + di, j + dj) {
                            if edge[x] && !done[x] {
                                done[x] = true;
                                stack.push((i + di, j + dj));
                            }
                        }
                    }
                }
            }
            let p = best.1;
            if size < 2
                || tracked
                    .iter()
                    .any(|q| q.truncate().distance(p.truncate()) < 0.6)
            {
                continue;
            }
            if let Some(person) = possible_person(
                p,
                &free_at,
                t,
                radius_m,
                blind,
                first_id + people.len() as u64,
            ) {
                people.push(person);
            }
        }
    }
    people
}

/// Someone who may be at `p` (with `blind.p`), walking out at
/// `blind.speed_mps` in each direction whose first steps `free_at` leaves
/// open; none if none is.
fn possible_person(
    p: DVec3,
    free_at: &dyn Fn(f64, f64) -> bool,
    t: f64,
    radius_m: f64,
    blind: &Blind,
    id: u64,
) -> Option<AgentForecast> {
    let ways: Vec<DVec3> = (0..DIRECTIONS)
        .map(|k| {
            let a = std::f64::consts::TAU * k as f64 / DIRECTIONS as f64;
            DVec3::new(a.cos(), a.sin(), 0.0)
        })
        .filter(|u| {
            let steps = (blind.run_m.max(0.4) / 0.2).round() as usize;
            (1..=steps).all(|k| {
                let s = 0.2 * k as f64;
                free_at(p.x + u.x * s, p.y + u.y * s)
            })
        })
        .collect();
    if ways.is_empty() {
        return None;
    }
    let each = blind.p / ways.len() as f64;
    let mut modes: Vec<TrajectoryMode> = ways
        .iter()
        .map(|u| TrajectoryMode {
            probability: each,
            states: vec![TimedState {
                t_s: t,
                position_m: p,
                velocity_mps: *u * blind.speed_mps,
            }],
        })
        .collect();
    if blind.p < 1.0 {
        // Nobody there: far out of anyone's way.
        modes.push(TrajectoryMode {
            probability: 1.0 - blind.p,
            states: vec![TimedState {
                t_s: t,
                position_m: p + DVec3::new(0.0, 0.0, 1.0e4),
                velocity_mps: DVec3::ZERO,
            }],
        });
    }
    Some(AgentForecast {
        agent_id: id,
        radius_m,
        half_height_m: 0.0,
        sigma0_m: 0.1,
        sigma_growth_mps: 0.15,
        modes,
    })
}
