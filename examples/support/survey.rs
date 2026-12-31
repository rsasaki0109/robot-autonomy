//! `--survey FILE` for `nav_brain.rs`: FILE for `--ground` from the robot's
//! own 3D lidar, while it is driven round by hand once. It is written every
//! few seconds and at the end.
//!
//! - **How high the body is:** what fits a cloud (`points`, held level) onto
//!   the ground found so far, and how the levelling is off: a plane of least
//!   squares; or, at the top of the stairs with the floor there not yet in
//!   sight, as far as it has gone on the slope its body is on (`lean`). The floor it starts on is 0. Where it is (`x`, `y`, `yaw`) it
//!   has to be told, as `nav_brain` always is.
//! - **What stands there:** cells of 0.1 m by 5 cm high that points fall in,
//!   unless as many beams go through, there or in what is tall there all
//!   together: people walk on, walls stay. As high as what is round it, a
//!   point is enough: near the robot few fall on the floor.
//! - **The top of a place:** from the lowest of it up, as far as there is no
//!   room (1 m) to go under. Holes up to 0.4 m across take after what is
//!   round them; anywhere else not seen is as high as a wall.

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

use glam::{DVec2, DVec3, Mat3, Vec3};

use crate::place::{level, moved, to_text, ways, Faces, Walls};

const RES_M: f64 = 0.1;
const LAYER_M: f64 = 0.05;
/// Points further off say too little of heights: half a degree is 5 cm.
const FAR_M: f64 = 6.0;
/// Room to go under (m).
const UNDER_M: f64 = 1.0;
/// How far the body may rise or sink from a cloud to the next (m).
const RISE_M: f64 = 0.15;
/// Beams stop short of what they hit by this (m).
const SHORT_M: f64 = 0.2;
/// How far off a beam still tells that nothing is there (m).
const CLEAR_M: f64 = 8.0;
/// What stands higher than this over what is lowest there (m) has to have
/// been seen for this long (s): not someone walking by.
const TALL_M: f64 = 0.3;
const STAYS_S: f64 = 1.5;
/// It has room this far round its middle where it walks (m).
const UNDER_BODY_M: f64 = 0.3;
const EVERY_S: f64 = 5.0;
/// How often it takes the walls it finds its place by from the map (s).
const WALLS_S: f64 = 0.5;

#[derive(Clone, Copy, Default)]
struct Cell {
    /// The clouds with a point in it, and those only going through.
    hits: u16,
    through: u16,
    /// The heights of its points, summed, and how many.
    sum: f32,
    n: u32,
    /// When it first and last had one (s).
    first: f64,
    last: f64,
}

impl Cell {
    fn stands(self) -> bool {
        self.hits >= 2 && 2 * self.hits > self.through
    }
}

/// The points in a place at a level, seen going a way, when the first and last came.
#[derive(Clone, Copy, Default)]
struct Face {
    sum: DVec2,
    n: u32,
    first: f64,
    last: f64,
}

/// By cell, level and way.
type Seen = HashMap<([i32; 2], usize, usize), Face>;

pub(crate) struct Survey {
    file: String,
    lidar: DVec3,
    cells: HashMap<[i32; 3], Cell>,
    /// The ground so far, where it is sure enough to stand on.
    ground: HashMap<[i32; 2], f64>,
    /// The body's height, once known.
    body: Option<f64>,
    /// Where it was, and how the ground rose there along x and y.
    last: Option<(DVec2, DVec2)>,
    /// Its body every 5 cm, and how the ground rose there.
    walked: Vec<(DVec3, DVec2)>,
    /// Whether a cloud has been fitted to the ground yet.
    fitted: bool,
    written: f64,
    /// To find its place by, made at a time; `None` where it is told.
    walls: Option<(f64, Option<Walls>)>,
    /// The points in each place, by its levels and the ways they were seen.
    faces: Seen,
}

/// Where points keep falling: walls.
fn walls(seen: &Seen) -> Faces {
    let mut faces = Faces::new();
    for (&(c, level, way), f) in seen {
        if f.n >= 6 && f.last - f.first >= STAYS_S {
            let cells = faces.entry((level, way)).or_default();
            cells.insert(c, f.sum / f64::from(f.n));
        }
    }
    faces
}

fn column(p: DVec2) -> [i32; 2] {
    let q = (p / RES_M).floor();
    [q.x as i32, q.y as i32]
}

fn cell(p: DVec3) -> [i32; 3] {
    let [i, j] = column(p.truncate());
    [i, j, (p.z / LAYER_M).floor() as i32]
}

impl Survey {
    /// To `file`; the lidar is at `lidar` on the body (m).
    pub(crate) fn new(file: &str, lidar: DVec3) -> Self {
        Self {
            file: file.into(),
            lidar,
            cells: HashMap::new(),
            ground: HashMap::new(),
            body: None,
            last: None,
            walked: Vec::new(),
            fitted: false,
            written: f64::NEG_INFINITY,
            walls: None,
            faces: HashMap::new(),
        }
    }

    /// It has only an odometry: its place is to be found on the map so far.
    pub(crate) fn find_place(&mut self) {
        self.walls = Some((f64::NEG_INFINITY, None));
    }

    /// Takes in a frame's `points` from `o`, facing `yaw`, at `t`. Where it
    /// is then: there, or where its place was found.
    pub(crate) fn see(
        &mut self,
        v: &serde_json::Value,
        mut o: DVec3,
        mut yaw: f64,
        t: f64,
    ) -> (DVec3, f64) {
        let on = DVec2::from_angle(yaw);
        let placed = |p: DVec3| (o.truncate() + on.rotate(p.truncate())).extend(p.z);
        let n = |p: &serde_json::Value, k: usize| p[k].as_f64().unwrap_or(f64::NAN);
        let points = v["points"].as_array().into_iter().flatten();
        let mut pts: Vec<DVec3> = points
            .map(|p| DVec3::new(n(p, 0), n(p, 1), n(p, 2)))
            .filter(|p| p.is_finite())
            .map(placed)
            .collect();
        let mut eye = placed(self.lidar);
        let slope = DVec2::new(n(&v["lean"], 0), n(&v["lean"], 1));
        let slope = on.rotate(if slope.is_finite() {
            slope
        } else {
            DVec2::ZERO
        });
        if let (Some(z), Some((at, was))) = (&mut self.body, self.last) {
            *z += (o.truncate() - at).dot(slope + was) / 2.0;
        }
        let near = |p: &DVec3| p.distance(o) < FAR_M;
        let close: Vec<DVec3> = pts.iter().copied().filter(near).collect();
        let lean = match (self.fit(&close, o.truncate()), self.body) {
            (Some(lean), _) => lean,
            (None, Some(z)) => DVec3::new(0.0, 0.0, z),
            (None, None) => return (o, yaw),
        };
        let raised = |p: DVec3| p + DVec3::Z * lean.dot((p - o).truncate().extend(1.0));
        eye = raised(eye);
        for p in &mut pts {
            *p = raised(*p);
        }
        self.body = Some(lean.z);
        if let Some((made, known)) = &mut self.walls {
            if t - *made >= WALLS_S {
                (*made, *known) = (t, Walls::new(&walls(&self.faces), RES_M));
            }
            let at = o.truncate();
            if let Some(by) = known.as_ref().and_then(|w| w.fit(&pts, at, eye.truncate())) {
                for p in &mut pts {
                    *p = moved(*p, at, by);
                }
                eye = moved(eye, at, by);
                o = moved(o, at, by);
                yaw += by.z;
            }
        }
        self.last = Some((o.truncate(), slope));
        let here = o.truncate().extend(lean.z);
        let last = self.walked.last();
        if last.is_none_or(|w| w.0.truncate().distance(o.truncate()) > 0.05) {
            self.walked.push((here, slope));
        }
        self.add(&pts, eye, t);
        pts.retain(|p| p.distance(eye) < FAR_M);
        self.renew(&pts);
        if t - self.written >= EVERY_S {
            self.written = t;
            self.write();
        }
        (o, yaw)
    }

    /// What to raise a cloud's points by: so much a metre along x and y
    /// from the robot, and all of them. `None` if it fits nothing.
    fn fit(&mut self, pts: &[DVec3], o: DVec2) -> Option<DVec3> {
        let start = || first_floor(pts).map(|z| DVec3::new(0.0, 0.0, -z));
        let Some(body) = self.body else {
            return start();
        };
        let known: Vec<(DVec3, f64)> = pts
            .iter()
            .filter_map(|p| Some((*p, self.level(column(p.truncate()), body)?)))
            .collect();
        let steps = (RISE_M / 0.01).round() as i32;
        let on = |z: f64| {
            let near = |q: &&(DVec3, f64)| (q.0.z + z - q.1).abs() < 0.04;
            known.iter().filter(near).count()
        };
        // Of as many, that nearest to the last.
        let (most, _, rise) = (-steps..=steps)
            .map(|k| (on(body + 0.01 * f64::from(k)), -k.abs(), k))
            .max()?;
        if most < 30 {
            // Standing where it began, the ground is not all there yet.
            return start().filter(|_| !self.fitted);
        }
        self.fitted = true;
        let mut lean = DVec3::new(0.0, 0.0, body + 0.01 * f64::from(rise));
        for _ in 0..3 {
            let (mut a, mut b) = (Mat3::ZERO, Vec3::ZERO);
            for (p, z) in &known {
                let q = (p.truncate() - o).extend(1.0);
                let off = z - p.z - lean.dot(q);
                if off.abs() < 0.08 {
                    let q = q.as_vec3();
                    a += Mat3::from_cols(q * q.x, q * q.y, q * q.z);
                    b += q * off as f32;
                }
            }
            // Held to a level as it was told, as if by a few points more.
            a += Mat3::from_diagonal(Vec3::new(20.0, 20.0, 0.01));
            if a.determinant() <= 0.0 {
                break;
            }
            lean += (a.inverse() * b).as_dvec3();
        }
        Some(lean)
    }

    /// The ground at `at` where it is flat and lower than the body: walls'
    /// tops and edges say little of how high that is.
    fn level(&self, [i, j]: [i32; 2], body: f64) -> Option<f64> {
        let z = *self.ground.get(&[i, j]).filter(|z| **z < body)?;
        let round = [[i - 1, j], [i + 1, j], [i, j - 1], [i, j + 1]];
        let flat = round.iter().filter_map(|q| self.ground.get(q));
        (flat.filter(|q| (**q - z).abs() < 0.05).count() >= 3).then_some(z)
    }

    /// The points and the beams to them into the cells.
    fn add(&mut self, pts: &[DVec3], eye: DVec3, t: f64) {
        let mut hit: HashSet<[i32; 3]> = HashSet::new();
        for p in pts.iter().filter(|p| p.distance(eye) < FAR_M) {
            let at = cell(*p);
            if let (Some(z), true) = (level(p.z), self.walls.is_some()) {
                for way in ways((p - eye).truncate()) {
                    let place = self.faces.entry((column(p.truncate()), z, way));
                    let face = place.or_insert(Face {
                        first: t,
                        ..Face::default()
                    });
                    (face.sum, face.n) = (face.sum + p.truncate(), face.n + 1);
                    face.last = t;
                }
            }
            let c = self.cells.entry(at).or_default();
            (c.sum, c.n) = (c.sum + p.z as f32, c.n + 1);
            if hit.insert(at) {
                c.hits = c.hits.saturating_add(1);
                if c.hits == 1 {
                    c.first = t;
                }
                c.last = t;
            }
        }
        let mut through: HashSet<[i32; 3]> = HashSet::new();
        for p in pts {
            let (way, far) = ((*p - eye).normalize_or_zero(), p.distance(eye));
            let far = (far - SHORT_M).min(CLEAR_M);
            let n = (far / LAYER_M).max(0.0) as i32;
            through.extend((0..n).map(|k| cell(eye + way * LAYER_M * f64::from(k))));
        }
        for at in through {
            // Not of what other beams of this cloud hit, there or a layer off.
            let [i, j, k] = at;
            if !(k - 1..=k + 1).any(|k| hit.contains(&[i, j, k])) {
                let c = self.cells.entry(at).or_default();
                c.through = c.through.saturating_add(1);
            }
        }
    }

    /// The ground under where points have just come, to fit the next cloud to.
    fn renew(&mut self, pts: &[DVec3]) {
        let places: HashSet<[i32; 2]> = pts.iter().map(|p| column(p.truncate())).collect();
        let low = (pts.iter().map(|p| p.z)).fold(f64::INFINITY, f64::min);
        let high = (pts.iter().map(|p| p.z)).fold(f64::NEG_INFINITY, f64::max);
        for at in places {
            let layers = (low / LAYER_M).floor() as i32 - 1..=(high / LAYER_M) as i32 + 1;
            let stands = layers.filter_map(|k| {
                let c = self.cells.get(&[at[0], at[1], k])?;
                Some((k, *c))
            });
            match top(stands) {
                Some(z) => self.ground.insert(at, z),
                None => self.ground.remove(&at),
            };
        }
    }

    /// FILE's text; `None` before anything is seen.
    fn text(&self) -> Option<String> {
        let mut columns: HashMap<[i32; 2], Vec<(i32, Cell)>> = HashMap::new();
        for ([i, j, k], c) in &self.cells {
            columns.entry([*i, *j]).or_default().push((*k, *c));
        }
        let mut tops: HashMap<[i32; 2], f64> = HashMap::new();
        for (at, mut stands) in columns {
            stands.sort_unstable_by_key(|s| s.0);
            tops.extend(top(stands.into_iter()).map(|z| (at, z)));
        }
        self.under_foot(&mut tops);
        self.few_points(&mut tops);
        let xs = || tops.keys().map(|k| k[0]);
        let ys = || tops.keys().map(|k| k[1]);
        let ([x0, y0], [x1, y1]) = ([xs().min()?, ys().min()?], [xs().max()?, ys().max()?]);
        let high = tops.values().copied().fold(f64::NEG_INFINITY, f64::max);
        for _ in 0..2 {
            let mut more = Vec::new();
            for at in (y0..=y1).flat_map(|j| (x0..=x1).map(move |i| [i, j])) {
                if tops.contains_key(&at) {
                    continue;
                }
                let round = (-1..=1).flat_map(|b| (-1..=1).map(move |a| [at[0] + a, at[1] + b]));
                let mut round: Vec<f64> = round.filter_map(|q| tops.get(&q).copied()).collect();
                if round.len() >= 4 {
                    round.sort_by(f64::total_cmp);
                    more.push((at, round[round.len() / 2]));
                }
            }
            tops.extend(more);
        }
        let mut text = String::new();
        let corner = [f64::from(x0) * RES_M, f64::from(y0) * RES_M];
        let _ = writeln!(text, "# origin: {:.1} {:.1}", corner[0], corner[1]);
        let _ = writeln!(text, "{} {} {RES_M}", x1 - x0 + 1, y1 - y0 + 1);
        for j in y0..=y1 {
            let row = (x0..=x1).map(|i| tops.get(&[i, j]).copied().unwrap_or(high + 3.0));
            let row: Vec<String> = row.map(|z| format!("{z:.2}")).collect();
            let _ = writeln!(text, "{}", row.join(" "));
        }
        to_text(&walls(&self.faces), &mut text);
        Some(text)
    }

    /// Of a floor seen at a slant, few points and more beams skimming over it
    /// may be all there is: enough where it is as high as what is round it.
    fn few_points(&self, tops: &mut HashMap<[i32; 2], f64>) {
        let mut few: HashMap<[i32; 2], Vec<f64>> = HashMap::new();
        for ([i, j, _], c) in self.cells.iter().filter(|c| c.1.n > 0) {
            if !tops.contains_key(&[*i, *j]) {
                let z = f64::from(c.sum) / f64::from(c.n);
                few.entry([*i, *j]).or_default().push(z);
            }
        }
        loop {
            let mut more = Vec::new();
            for (at, zs) in &few {
                let round = (-3..=3).flat_map(|b| (-3..=3).map(move |a| [at[0] + a, at[1] + b]));
                let mut round: Vec<f64> = round.filter_map(|q| tops.get(&q).copied()).collect();
                if round.len() < 5 {
                    continue;
                }
                round.sort_by(f64::total_cmp);
                let mid = round[round.len() / 2];
                let off = |z: &f64| (z - mid).abs();
                let near = zs.iter().min_by(|a, b| off(a).total_cmp(&off(b)));
                more.extend(near.filter(|z| off(z) < LAYER_M).map(|z| (*at, *z)));
            }
            if more.is_empty() {
                return;
            }
            for (at, z) in more {
                few.remove(&at);
                tops.insert(at, z);
            }
        }
    }

    /// Where it has walked there is ground, whether seen or not (its nose is
    /// up at the top of the stairs), and nobody who walked by there stands.
    fn under_foot(&self, tops: &mut HashMap<[i32; 2], f64>) {
        // How high the body was over it wherever that was seen: on steps not
        // the same as on the floor, so of the last and next metre.
        let over = |w: &(DVec3, DVec2)| {
            let top = tops.get(&column(w.0.truncate()))?;
            Some((w.0.truncate(), w.0.z - top)).filter(|o| (0.0..1.0).contains(&o.1))
        };
        let stood: Vec<(DVec2, f64)> = self.walked.iter().filter_map(over).collect();
        let round = |p: DVec2, r: f64| {
            let near = stood.iter().filter(|o| o.0.distance(p) < r);
            let mut near: Vec<f64> = near.map(|o| o.1).collect();
            near.sort_by(f64::total_cmp);
            near.get(near.len() / 2).copied()
        };
        let mut under: HashMap<[i32; 2], (f64, f64)> = HashMap::new();
        for (p, slope) in &self.walked {
            let at = p.truncate();
            let Some(stood) = round(at, 1.0).or_else(|| round(at, f64::INFINITY)) else {
                return;
            };
            let [i, j] = column(p.truncate());
            for at in (-3..=3).flat_map(|b| (-3..=3).map(move |a| [i + a, j + b])) {
                let mid = DVec2::new(f64::from(at[0]) + 0.5, f64::from(at[1]) + 0.5) * RES_M;
                let d = mid - p.truncate();
                let nearest = under.get(&at).map_or(UNDER_BODY_M, |u| u.0);
                if d.length() < nearest {
                    under.insert(at, (d.length(), p.z - stood + slope.dot(d)));
                }
            }
        }
        for (at, (_, z)) in under {
            let seen = tops.entry(at).or_insert(z);
            if (*seen - z).abs() > TALL_M {
                *seen = z;
            }
        }
    }

    /// Writes FILE, all of it or not at all.
    pub(crate) fn write(&self) {
        let Some(text) = self.text() else { return };
        let part = format!("{}.part", self.file);
        let done = std::fs::write(&part, text).and_then(|()| std::fs::rename(&part, &self.file));
        if let Err(e) = done {
            eprintln!("--survey {}: {e}", self.file);
        }
    }
}

/// The floor in the first cloud: the lowest 4 cm with a fair share of the
/// points up to a metre from the lowest.
fn first_floor(pts: &[DVec3]) -> Option<f64> {
    let mut z: Vec<f64> = pts.iter().map(|p| p.z).collect();
    z.sort_by(f64::total_cmp);
    let within = |from: f64, d: f64| {
        let first = z.partition_point(|q| *q < from);
        &z[first..z.partition_point(|q| *q <= from + d)]
    };
    let most = z.iter().map(|q| within(*q, 0.08).len()).max()?;
    let from = z.iter().find(|q| 2 * within(**q, 0.08).len() >= most)?;
    let floor = within(*from, 0.08);
    (floor.len() >= 30).then(|| floor[floor.len() / 2])
}

/// The top of what stands in a place, from its layers, lowest first. Of what
/// is tall, all layers together have to have been hit more than gone through:
/// few beams go through at the height of a head, so there someone who walked
/// by would stay.
fn top(stands: impl Iterator<Item = (i32, Cell)>) -> Option<f64> {
    let mean = |c: &Cell| f64::from(c.sum) / f64::from(c.n);
    let all: Vec<(i32, Cell)> = stands.collect();
    let stands = || all.iter().copied().filter(|l| l.1.stands());
    // From where beams first came by: a head alone is over nothing.
    let low = all.first()?.0;
    let high = stands().next_back()?.0;
    let tall = |k: i32| f64::from(k - low) * LAYER_M > TALL_M;
    let (hits, through) = (all.iter().filter(|l| tall(l.0) && l.0 <= high))
        .fold((0, 0), |(h, t), (_, c)| {
            (h + u32::from(c.hits), t + u32::from(c.through))
        });
    let walks = hits <= through;
    let mut layers: Vec<(i32, Cell)> = Vec::new();
    for (k, c) in stands() {
        if tall(k) && (walks || c.last - c.first < STAYS_S) {
            continue;
        }
        if let Some((last, _)) = layers.last() {
            if f64::from(k - last) * LAYER_M > UNDER_M {
                break;
            }
        }
        layers.push((k, c));
    }
    let (last, _) = *layers.last()?;
    // A flat top is in two layers, or three, with the noise.
    let of = layers.iter().filter(|l| l.0 >= last - 2);
    let highest = mean(&layers.last()?.1);
    let (sum, n) = of
        .filter(|l| highest - mean(&l.1) < 0.08)
        .fold((0.0, 0), |(s, n), (_, c)| (s + f64::from(c.sum), n + c.n));
    Some(sum / f64::from(n))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A floor, a step of 0.2 m from x = 2 on, and a wall at x = 3.5, as seen
    /// from 0.3 m over the ground at `x`; with someone at `person`.
    fn cloud(x: f64, person: Option<f64>) -> serde_json::Value {
        let body = 0.3 + if x > 2.0 { 0.2 } else { 0.0 };
        let mut pts = Vec::new();
        for j in -10..=10 {
            let y = f64::from(j) * 0.1 + 0.05;
            for i in 0..35 {
                let at = f64::from(i) * 0.1 + 0.05;
                let z = if at > 2.0 { 0.2 } else { 0.0 };
                let behind = person.is_some_and(|p| at > p && y.abs() < 0.3);
                if (at - x).abs() > 0.3 && !behind {
                    pts.push([at - x, y, z - body]);
                }
            }
            for k in 0..30 {
                let z = f64::from(k) * 0.05 + 0.025;
                match person {
                    Some(p) if y.abs() < 0.3 => pts.push([p - x, y, z - body]),
                    _ => pts.push([3.55 - x, y, 0.2 + z - body]),
                }
            }
        }
        serde_json::json!({ "points": pts, "lean": [0.0, 0.0] })
    }

    #[test]
    fn a_step_and_a_wall_but_not_who_walked_by() {
        let mut survey = Survey::new("", DVec3::new(0.0, 0.0, 0.1));
        survey.written = f64::INFINITY; // no file
        for k in 0..60 {
            let person = (20..26).contains(&k).then_some(1.25);
            let v = cloud(0.55, person);
            survey.see(&v, DVec3::new(0.55, 0.05, 0.0), 0.0, f64::from(k) * 0.1);
        }
        let text = survey.text().expect("seen");
        let rows: Vec<Vec<f64>> = text.lines().skip(2).map(row).collect();
        let origin = row(text.lines().next().unwrap().trim_start_matches("# origin:"));
        let top = |x: f64, y: f64| {
            rows[((y - origin[1]) / RES_M) as usize][((x - origin[0]) / RES_M) as usize]
        };
        for (x, z) in [(1.05, 0.0), (1.25, 0.0), (1.85, 0.0), (2.55, 0.2)] {
            assert!((top(x, 0.05) - z).abs() < 0.03, "{x}: {}", top(x, 0.05));
        }
        assert!(top(3.55, 0.05) > 1.4);
    }

    #[test]
    fn a_head_few_beams_pass_goes_with_the_body_under_it() {
        let layer = |k: i32, hits: u16, through: u16| {
            let sum = (f64::from(k) + 0.5) * LAYER_M * f64::from(hits);
            let cell = Cell {
                hits,
                through,
                sum: sum as f32,
                n: hits.into(),
                first: 0.0,
                last: 10.0,
            };
            (k, cell)
        };
        let floor = || std::iter::once(layer(0, 50, 0));
        let body = (7..30).map(|k| layer(k, 2, 40));
        let head = (30..35).map(|k| layer(k, 5, 1));
        let z = top(floor().chain(body).chain(head)).expect("a floor");
        assert!((z - 0.025).abs() < 1e-3, "{z}");
        let wall = (7..35).map(|k| layer(k, 20, 2));
        assert!(top(floor().chain(wall)).expect("a wall") > 1.6);
    }

    #[test]
    fn few_points_count_where_the_floor_round_them_is_as_high() {
        let mut survey = Survey::new("", DVec3::ZERO);
        let once = |z: f64| Cell {
            hits: 1,
            through: 20,
            sum: z as f32,
            n: 1,
            ..Cell::default()
        };
        let floor = (0..5).flat_map(|i| (0..5).map(move |j| ([i, j], 0.0)));
        let mut tops: HashMap<[i32; 2], f64> = floor.collect();
        survey.cells.insert([5, 2, 0], once(0.01));
        survey.cells.insert([5, 3, 8], once(0.42)); // someone's knee
        survey.few_points(&mut tops);
        assert!(tops[&[5, 2]] < 0.02);
        assert!(!tops.contains_key(&[5, 3]));
    }

    fn row(line: &str) -> Vec<f64> {
        line.split_whitespace()
            .map(|v| v.parse().unwrap())
            .collect()
    }
}
