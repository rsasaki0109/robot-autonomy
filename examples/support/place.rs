//! `--place` for `nav_brain.rs`: where the robot is, from its 3D lidar and
//! the walls it knows (`--ground`, or those `--survey` is just finding).
//!
//! A wall is a line of places at a height, each 0.2 m of it for itself, and
//! as seen from one side: a rail is not where it is from the other. From
//! where the odometry carries the last place, the points are moved square to
//! the walls nearest to them, onto them, by least squares; what is further
//! off than 0.35 m is people, or not known. The reply's `at` says where: the
//! node keeps the odometry's frame on the map by it.

use std::collections::HashMap;
use std::fmt::Write as _;

use glam::{DVec2, DVec3, Mat3, Vec3};

const RISE_M: f64 = 0.2;
/// Lower than this over the lowest floor there are but feet and first steps.
const LOWEST_M: f64 = 0.3;
const LEVELS: usize = 14;
/// How far from a wall a point may be to be of it (m).
const REACH_M: f64 = 0.35;
/// So far off, a point counts a quarter (m).
const SOFT_M: f64 = 0.15;
/// The odometry's word counts as much as so many points on a wall.
const TOLD: f32 = 10.0;
/// And its word for how far it went as this share of all points on walls:
/// where few of them tell how far, one who walks by would tell instead.
const TRUST: f32 = 0.1;
const MOST: usize = 1500;
const FEWEST: usize = 60;
/// The share of the points of walls that has to be on them.
const FITS: f64 = 0.4;
/// So near a wall's line, a point is on it (m).
const ON_M: f64 = 0.06;

/// The ways a beam goes: +x, -x, +y, -y, and the cell it came from there.
const WAYS: [[i32; 2]; 4] = [[-1, 0], [1, 0], [0, -1], [0, 1]];

/// The two of `WAYS` that `beam` goes.
pub(crate) fn ways(beam: DVec2) -> [usize; 2] {
    [usize::from(beam.x < 0.0), 2 + usize::from(beam.y < 0.0)]
}

/// The level of a point at `z` (m).
pub(crate) fn level(z: f64) -> Option<usize> {
    let level = ((z - LOWEST_M) / RISE_M).floor();
    (level >= 0.0 && level < LEVELS as f64).then_some(level as usize)
}

/// Where the points on what stands in each cell are, by level and way.
pub(crate) type Faces = HashMap<(usize, usize), HashMap<[i32; 2], DVec2>>;

/// The walls of a map of the top of what stands in each cell of `res` (m),
/// the first one's corner at 0, 0: where the cell before is not as high.
pub(crate) fn of_tops(tops: &HashMap<[i32; 2], f64>, res: f64) -> Faces {
    let mut faces = Faces::new();
    for (&[i, j], &top) in tops {
        for (way, [a, b]) in WAYS.into_iter().enumerate() {
            let Some(before) = tops.get(&[i + a, j + b]) else {
                continue;
            };
            let to = DVec2::new(f64::from(a), f64::from(b));
            let face = middle([i, j], res) + to * res / 2.0;
            for k in 0..LEVELS {
                let over = LOWEST_M + RISE_M * (k as f64 + 1.0);
                if top >= over && *before < over {
                    faces.entry((k, way)).or_default().insert([i, j], face);
                }
            }
        }
    }
    faces
}

/// The walls as lines of FILE's text that are no heights.
pub(crate) fn to_text(faces: &Faces, text: &mut String) {
    let mut faces: Vec<_> = faces.iter().collect();
    faces.sort_by_key(|f| *f.0);
    for ((level, way), cells) in faces {
        let _ = write!(text, "# walls: {level} {way}");
        let mut cells: Vec<_> = cells.values().collect();
        cells.sort_by(|a, b| (a.x, a.y).partial_cmp(&(b.x, b.y)).expect("numbers"));
        for p in cells {
            let _ = write!(text, " {:.2} {:.2}", p.x, p.y);
        }
        text.push('\n');
    }
}

/// From FILE's text, `origin` at 0, 0; `None` if there are none in it.
pub(crate) fn from_text(text: &str, origin: DVec2, res: f64) -> Option<Faces> {
    let mut faces = Faces::new();
    for line in text.lines().filter_map(|l| l.strip_prefix("# walls:")) {
        let mut of = line.split_whitespace();
        let level: usize = of.next()?.parse().ok()?;
        let way: usize = of.next()?.parse().ok()?;
        let at: Vec<f64> = of.map(str::parse).collect::<Result<_, _>>().ok()?;
        if level >= LEVELS || way >= WAYS.len() {
            return None;
        }
        let cells = faces.entry((level, way)).or_default();
        let (xs, ys) = (at.iter().step_by(2), at.iter().skip(1).step_by(2));
        for (&x, &y) in xs.zip(ys) {
            let p = DVec2::new(x, y) - origin;
            let c = (p / res).floor();
            cells.insert([c.x as i32, c.y as i32], p);
        }
    }
    (!faces.is_empty()).then_some(faces)
}

/// The line of the wall at a place: a point on it, and square to it.
#[derive(Clone, Copy)]
struct Line {
    at: DVec2,
    square: DVec2,
    /// The place.
    here: DVec2,
}

const NONE: u32 = u32::MAX;

pub(crate) struct Walls {
    res: f64,
    /// The first cell, and how many there are.
    first: [i32; 2],
    size: [usize; 2],
    /// By level and way, the lines, and which one is nearest to each cell.
    lines: HashMap<(usize, usize), (Vec<Line>, Vec<u32>)>,
}

impl Walls {
    pub(crate) fn new(faces: &Faces, res: f64) -> Option<Self> {
        let rim = (REACH_M / res).ceil() as i32 + 1;
        let ends = |k: usize| {
            let ks = || faces.values().flat_map(|l| l.keys().map(|c| c[k]));
            Some((ks().min()? - rim, ks().max()? + rim))
        };
        let ((x0, x1), (y0, y1)) = (ends(0)?, ends(1)?);
        let size = [(x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize];
        let near: Vec<(i32, i32, f64)> = (-rim..=rim)
            .flat_map(|b| (-rim..=rim).map(move |a| (a, b)))
            .map(|(a, b)| (a, b, res * f64::from(a).hypot(f64::from(b))))
            .filter(|n| n.2 < REACH_M)
            .collect();
        let lined = |(&(level, way), cells): (_, &HashMap<[i32; 2], DVec2>)| {
            let mut nearest = vec![(NONE, f64::INFINITY); size[0] * size[1]];
            let mut lines = Vec::new();
            for (&[i, j], &here) in cells {
                let round = near.iter().map(|n| [i + n.0, j + n.1]);
                let round: Vec<DVec2> = round.filter_map(|c| cells.get(&c).copied()).collect();
                let Some(line) = line(&round, here).filter(|l| l.faces(way)) else {
                    continue;
                };
                for &(a, b, d) in &near {
                    let k = (j + b - y0) as usize * size[0] + (i + a - x0) as usize;
                    if d < nearest[k].1 {
                        nearest[k] = (lines.len() as u32, d);
                    }
                }
                lines.push(line);
            }
            let nearest = nearest.into_iter().map(|n| n.0).collect();
            ((level, way), (lines, nearest))
        };
        Some(Self {
            res,
            first: [x0, y0],
            size,
            lines: faces.iter().map(lined).collect(),
        })
    }

    /// How far `p` is off the line of the wall nearest to it at its height,
    /// of those a `beam` that way meets, and square to it; `None` if none is
    /// near.
    fn off(&self, p: DVec3, beam: DVec2) -> Option<(f64, DVec2)> {
        let (level, q) = (level(p.z)?, p.truncate());
        let first = DVec2::new(f64::from(self.first[0]), f64::from(self.first[1]));
        let c = (q / self.res).floor() - first;
        let [nx, ny] = self.size;
        if c.x < 0.0 || c.y < 0.0 || c.x >= nx as f64 || c.y >= ny as f64 {
            return None;
        }
        let k = c.y as usize * nx + c.x as usize;
        let of = |way: usize| {
            let (lines, nearest) = self.lines.get(&(level, way))?;
            let line = lines.get(nearest[k] as usize)?;
            // Beyond where a wall has been seen to, it may go on.
            let along = (q - line.here).dot(line.square.perp()).abs();
            let far = (q - line.at).dot(line.square);
            (along <= self.res && far.abs() < REACH_M).then_some((far, line.square))
        };
        let found = ways(beam).into_iter().filter_map(of);
        found.min_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
    }

    /// The share of the points of walls among `pts`, seen from `eye`, that are
    /// on one of its walls.
    pub(crate) fn share(&self, pts: &[DVec3], eye: DVec2) -> f64 {
        let high = || pts.iter().filter(|p| level(p.z).is_some());
        let on = |p: &&DVec3| {
            let off = self.off(**p, p.truncate() - eye);
            off.is_some_and(|(far, _)| far.abs() < ON_M)
        };
        high().filter(on).count() as f64 / high().count().max(1) as f64
    }

    /// How to move `pts` (on the map, by the place told) about the robot at
    /// `o`, its lidar at `eye`, onto the walls: along x and y (m), then round
    /// (rad). `None` if they fit too badly.
    pub(crate) fn fit(&self, pts: &[DVec3], o: DVec2, eye: DVec2) -> Option<DVec3> {
        self.onto(pts, o, eye, TRUST)
    }

    /// The same where nothing is told: `o` is but a guess.
    pub(crate) fn settle(&self, pts: &[DVec3], o: DVec2, eye: DVec2) -> Option<DVec3> {
        self.onto(pts, o, eye, 0.0)
    }

    fn onto(&self, pts: &[DVec3], o: DVec2, eye: DVec2, trust: f32) -> Option<DVec3> {
        let high = || pts.iter().copied().filter(|p| level(p.z).is_some());
        let every = high().count() / MOST + 1;
        let walls: Vec<DVec3> = high().step_by(every).collect();
        let off = |p: DVec3, by: DVec3| {
            let q = moved(p, o, by);
            Some((q, self.off(q, p.truncate() - eye)?))
        };
        let mut by = DVec3::ZERO;
        for _ in 0..12 {
            let (mut a, mut b, mut n) = (Mat3::ZERO, Vec3::ZERO, 0);
            for (q, (far, square)) in walls.iter().filter_map(|p| off(*p, by)) {
                n += 1;
                let arm = (q.truncate() - o - by.truncate()).perp();
                let j = DVec3::new(square.x, square.y, square.dot(arm)).as_vec3();
                let w = (1.0 + (far / SOFT_M).powi(2)).powi(-2) as f32;
                a += Mat3::from_cols(j * j.x, j * j.y, j * j.z) * w;
                b -= j * (w * far as f32);
            }
            if n < FEWEST {
                return None;
            }
            // A turn of 0.1 rad counts as much as 0.5 m.
            let there = TOLD + trust * n as f32;
            let told = Vec3::new(there, there, 25.0 * TOLD);
            a += Mat3::from_diagonal(told);
            b -= told * by.as_vec3();
            let step = (a.inverse() * b).as_dvec3();
            by += step;
            if step.truncate().length() < 1e-3 && step.z.abs() < 2e-4 {
                break;
            }
        }
        let on = |p: &&DVec3| off(**p, by).is_some_and(|f| f.1 .0.abs() < 0.12);
        let share = walls.iter().filter(on).count() as f64 / walls.len() as f64;
        (share >= FITS).then_some(by)
    }
}

impl Line {
    /// Whether it is a wall to a beam that goes `way`, not one along it.
    fn faces(&self, way: usize) -> bool {
        let of = if way < 2 {
            self.square.x
        } else {
            self.square.y
        };
        of.abs() > 0.7
    }
}

pub(crate) fn middle([i, j]: [i32; 2], res: f64) -> DVec2 {
    DVec2::new(f64::from(i) + 0.5, f64::from(j) + 0.5) * res
}

/// The line that `round` lie on, round `here`; `None` if they lie on none.
fn line(round: &[DVec2], here: DVec2) -> Option<Line> {
    if round.len() < 4 {
        return None;
    }
    let at = round.iter().sum::<DVec2>() / round.len() as f64;
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for d in round.iter().map(|q| *q - at) {
        (xx, xy, yy) = (xx + d.x * d.x, xy + d.x * d.y, yy + d.y * d.y);
    }
    let (mid, half) = ((xx + yy) / 2.0, ((xx - yy) / 2.0).hypot(xy));
    let along = 0.5 * (2.0 * xy).atan2(xx - yy);
    let square = DVec2::from_angle(along).perp();
    (mid - half < 0.12 * (mid + half)).then_some(Line { at, square, here })
}

/// `p` turned about `o` by `by.z`, then moved by the rest of it.
pub(crate) fn moved(p: DVec3, o: DVec2, by: DVec3) -> DVec3 {
    let turned = DVec2::from_angle(by.z).rotate(p.truncate() - o);
    (o + turned + by.truncate()).extend(p.z)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A room of 6 by 4 m with a rail across a part of it, and someone.
    #[test]
    fn points_go_back_onto_the_walls_they_are_of() {
        let mut tops = HashMap::new();
        for (i, j) in (0..60).flat_map(|i| (0..40).map(move |j| (i, j))) {
            let wall = i == 0 || j == 0 || i == 59 || j == 39;
            let rail = i == 45 && j > 15;
            let top = if wall { 2.5 } else { f64::from(rail) };
            tops.insert([i, j], top);
        }
        let mut text = String::new();
        to_text(&of_tops(&tops, 0.1), &mut text);
        let faces = from_text(&text, DVec2::ZERO, 0.1).expect("walls");
        let walls = Walls::new(&faces, 0.1).expect("a room");
        // From either side of the rail.
        for (o, rail) in [(DVec2::new(2.0, 1.5), 4.5), (DVec2::new(5.2, 2.5), 4.6)] {
            let mut pts = Vec::new();
            for z in (0..20).map(|k| 0.05 + 0.1 * f64::from(k)) {
                for k in 1..59 {
                    let x = 0.1 * f64::from(k) + 0.05;
                    pts.extend([DVec3::new(x, 0.1, z), DVec3::new(x, 3.9, z)]);
                    if k < 39 {
                        pts.extend([DVec3::new(0.1, x, z), DVec3::new(5.9, x, z)]);
                    }
                    if (16..39).contains(&k) && z < 1.0 {
                        pts.push(DVec3::new(rail, x, z));
                    }
                }
                for k in 0..20 {
                    let (s, c) = (0.3 * f64::from(k)).sin_cos();
                    pts.push(DVec3::new(3.0 + 0.2 * c, 2.0 + 0.2 * s, z));
                }
            }
            let off = DVec3::new(0.12, -0.08, 0.04);
            let told: Vec<DVec3> = pts.iter().map(|p| moved(*p, o, off)).collect();
            // As the odometry says otherwise, not all of the way at once.
            let some = walls.fit(&told, o, o).expect("fits").truncate();
            let by = walls.settle(&told, o, o).expect("fits");
            assert!((0.5..1.0).contains(&(some.length() / by.truncate().length())));
            for p in &pts {
                let back = moved(moved(*p, o, off), o, by);
                assert!(back.distance(*p) < 0.02, "{p} {back}");
            }
            assert!(walls.fit(&told[..20], o, o).is_none());
        }
    }
}
