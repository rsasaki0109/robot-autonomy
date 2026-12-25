//! Where the robot is on the map, told nothing (no `/initialpose`).
//!
//! [`Locator`] looks for a scan over the whole map: every free place, every
//! heading, by branch and bound over the distances to the walls. Rooms look
//! alike, so a good fit is not yet an answer. Each place found is then asked
//! what the laser should have seen from there: a return nearer than the wall
//! may be a person; one from behind a wall cannot be. Only when one place
//! explains what was seen clearly better than every other is it
//! [`Answer::Here`]. Otherwise the robot has to see more: as it is moved, what
//! it saw at up to [`VIEWS`] places counts together ([`about`] moves it).

use crate::localise::fitted;
use crate::relocalise::{placed, Relocaliser};
use crate::{compose, inverse, wrap, Pose};

/// Views kept, and how far apart (m, rad).
const VIEWS: usize = 6;
const APART_M: f64 = 0.4;
const APART_RAD: f64 = 0.6;
/// Places kept from a search.
const PLACES: usize = 300;
/// Of these, those this far apart are two places (m, rad).
const SAME_M: f64 = 0.4;
const SAME_RAD: f64 = 0.25;
/// The search's cost: each return's distance to a wall, at most this (m); a
/// place is dropped with a mean over `WORST`, or `BEHIND` that of the best.
const AT_MOST: u32 = 250;
const WORST: f64 = 0.14;
const BEHIND: f64 = 0.05;
/// The search's finest grid (cells), and how often that doubles.
const FINEST: usize = 2;
const LEVELS: usize = 5;
/// The robot's middle is no nearer a wall than this (m).
const CLEAR_M: f64 = 0.12;
/// What each beam says against a place that should not have given it: nearer
/// than the wall; from behind one, or none where there is one.
const NEARER: f64 = 1.5;
const BEYOND: f64 = 3.0;
/// Half the width of what stops a beam (m).
const ASIDE_M: f64 = 0.06;
/// Neighbouring beams say the same: a scan counts as this many.
const BEAMS: f64 = 30.0;
/// By how much a place must beat the next (as in `Told::against`), and the
/// share of all beams that must be explained.
const CLEARLY: f64 = 4.0;
const EXPLAINED: f64 = 0.6;
/// It is believed at once with this share of the returns on walls and no more
/// than this of the beams impossible; or, less sure, when `LOOKS` looks in a
/// row have it as the best. Chosen on 400 tries of `examples/locate_check.rs`.
const AT_ONCE: (f64, f64) = (0.8, 0.01);
const IN_A_ROW: (f64, f64) = (0.6, 0.02);
const LOOKS: usize = 3;
/// Fewer returns than this say nothing.
const FEWEST: usize = 25;

/// A scan, in the robot's frame.
#[derive(Clone)]
pub struct View {
    /// The laser's place on the robot.
    pub laser: Pose,
    /// Beams: angle on the laser, and the range; None: nothing in reach.
    pub beams: Vec<(f64, Option<f64>)>,
    /// How far the laser sees (m).
    pub reach: f64,
    /// The robot in the odometry's frame.
    pub odom: Pose,
}

impl View {
    /// Up to 180 beams of a scan. A range over `range_max` (or infinite) is
    /// nothing in reach; one that is no number, or under 5 cm, says nothing.
    pub fn new(
        ranges: &[f32],
        (angle_min, increment, range_max): (f64, f64, f64),
        laser: Pose,
        odom: Pose,
    ) -> Self {
        let every = ranges.len().div_ceil(180).max(1);
        let beam = |(i, r): (usize, &f32)| {
            let r = f64::from(*r);
            let angle = angle_min + i as f64 * increment;
            (r > 0.05).then_some((angle, (r < range_max).then_some(r)))
        };
        Self {
            laser,
            beams: ranges
                .iter()
                .enumerate()
                .step_by(every)
                .filter_map(beam)
                .collect(),
            reach: range_max,
            odom,
        }
    }

    fn all_round(&self) -> bool {
        let ends = self.beams.first().zip(self.beams.last());
        ends.is_some_and(|(a, b)| (b.0 - a.0).abs() > 5.5)
    }

    /// Its returns, in the robot's frame.
    fn points(&self) -> Vec<[f64; 2]> {
        let [x, y, yaw] = self.laser;
        let returns = self
            .beams
            .iter()
            .filter_map(|(a, r)| Some((yaw + a, (*r)?)));
        returns
            .map(|(a, r)| [x + r * a.cos(), y + r * a.sin()])
            .collect()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Answer {
    /// The robot's place at the last view.
    Here(Pose),
    /// This many places would do (0: none on this map).
    Unsure(usize),
}

impl Default for Answer {
    fn default() -> Self {
        Self::Unsure(0)
    }
}

/// What to do to see more, not knowing where on the map: slowly ahead where
/// the returns (in the robot's frame) leave room for `radius`, else round, to
/// the side with more of it and on that way (`turning`) until there is.
pub fn about(returns: &[[f64; 2]], radius: f64, turning: &mut f64) -> [f64; 3] {
    let wide = radius + 0.1;
    let ahead = |p: &&[f64; 2]| p[0] > 0.0 && p[1].abs() < wide;
    let room = returns.iter().filter(ahead).map(|p| p[0]);
    let room = room.fold(f64::INFINITY, f64::min) - radius;
    // It turns until there is more room than it stopped for.
    let enough = if *turning == 0.0 { 0.35 } else { 0.8 };
    if room > enough {
        *turning = 0.0;
        return [(0.5 * (room - 0.25)).clamp(0.0, 0.2), 0.0, 0.0];
    }
    if *turning == 0.0 {
        let side = |left: bool| {
            let near = returns.iter().filter(|p| (p[1] > 0.0) == left);
            near.map(|p| 1.0 / p[0].hypot(p[1]).max(0.1).powi(2))
                .sum::<f64>()
        };
        *turning = if side(true) < side(false) { 0.6 } else { -0.6 };
    }
    [0.0, 0.0, *turning]
}

/// What one view says of a place.
#[derive(Clone, Copy, Default)]
struct Told {
    against: f64,
    explained: f64,
    impossible: f64,
    on_walls: f64,
}

#[derive(Default)]
pub struct Locator {
    /// The views, oldest first, and their returns.
    views: Vec<(View, Vec<[f64; 2]>)>,
    /// How many looks in a row were fairly sure of the odometry's frame
    /// lying here.
    row: (usize, Pose),
    /// The best place of the last look, and why.
    pub best: Option<Best>,
}

/// The best place found, and what speaks for it.
#[derive(Clone, Copy, Debug)]
pub struct Best {
    pub at: Pose,
    /// How much more speaks against the next best.
    pub ahead: f64,
    /// The shares of all beams explained, and impossible from there.
    pub explained: f64,
    pub impossible: f64,
    /// The share of the returns that lie on a wall.
    pub on_walls: f64,
    pub crowded: bool,
}

impl Locator {
    /// Whether the robot, at `odom` now, would see something new.
    pub fn wants(&self, odom: Pose) -> bool {
        self.views.last().is_none_or(|(v, _)| {
            let [dx, dy, turn] = compose(inverse(v.odom), odom);
            // A laser that sees all round sees the same, turned.
            dx.hypot(dy) > APART_M || turn.abs() > APART_RAD && !v.all_round()
        })
    }

    /// Takes a view, and says where that is. `free`: whether a cell is known
    /// to be free.
    pub fn look(&mut self, map: &Relocaliser, free: &[bool], view: View) -> Answer {
        self.best = None;
        let points = view.points();
        if points.len() < FEWEST {
            return Answer::Unsure(usize::MAX);
        }
        if self.views.len() == VIEWS {
            self.views.remove(0);
        }
        let now = view.odom;
        let found = search(map, free, &points);
        self.views.push((view, points));
        let crowded = found.len() >= PLACES;
        let mut places: Vec<(Told, Pose)> = Vec::new();
        for place in found {
            let odom_at = compose(place, inverse(now));
            let (told, at) = self.asked(map, free, odom_at);
            let same = places.iter().position(|p| near(p.1, at));
            match same {
                Some(k) if told.against < places[k].0.against => places[k] = (told, at),
                Some(_) => {}
                None => places.push((told, at)),
            }
        }
        places.sort_by(|a, b| a.0.against.total_cmp(&b.0.against));
        let Some(&(best, at)) = places.first() else {
            self.row.0 = 0;
            return Answer::Unsure(0);
        };
        self.best = Some(Best {
            at,
            ahead: places.get(1).map_or(99.0, |p| p.0.against - best.against),
            explained: best.explained,
            impossible: best.impossible,
            on_walls: best.on_walls,
            crowded,
        });
        let rivals = places
            .iter()
            .filter(|p| p.0.against < best.against + CLEARLY)
            .count();
        let clear = rivals == 1 && !crowded && best.explained >= EXPLAINED;
        let sure = |(on_walls, impossible): (f64, f64)| {
            clear && best.on_walls >= on_walls && best.impossible <= impossible
        };
        // The same place as the last time, where the odometry has it now?
        let same = near(compose(self.row.1, now), at);
        self.row = (
            if !sure(IN_A_ROW) {
                0
            } else if same {
                self.row.0 + 1
            } else {
                1
            },
            compose(at, inverse(now)),
        );
        if sure(AT_ONCE) || self.row.0 >= LOOKS {
            Answer::Here(at)
        } else if best.explained < EXPLAINED {
            Answer::Unsure(0)
        } else {
            Answer::Unsure(rivals.max(2))
        }
    }

    /// What all views say of the odometry's frame lying at `odom_at`; and
    /// where the last has the robot. From the last back, each fitted near
    /// where the odometry has it from the one after.
    fn asked(&self, map: &Relocaliser, free: &[bool], mut odom_at: Pose) -> (Told, Pose) {
        let mut all = Told::default();
        let mut last = None;
        for (view, points) in self.views.iter().rev() {
            let guess = compose(odom_at, view.odom);
            let at = fitted(map, points, guess, (0.1, 0.07), (0.1, 0.03));
            odom_at = compose(at, inverse(view.odom));
            last.get_or_insert(at);
            let told = told(map, free, view, at);
            all.against += told.against;
            all.explained += told.explained;
            all.impossible += told.impossible;
            all.on_walls += told.on_walls;
        }
        let n = self.views.len() as f64;
        all.explained /= n;
        all.impossible /= n;
        all.on_walls /= n;
        (all, last.unwrap_or(odom_at))
    }
}

fn near(a: Pose, b: Pose) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) < SAME_M && wrap(a[2] - b[2]).abs() < SAME_RAD
}

/// What the laser should see from `at`, against what it saw.
fn told(map: &Relocaliser, free: &[bool], view: &View, at: Pose) -> Told {
    let [x, y, yaw] = compose(at, view.laser);
    let mut t = Told::default();
    for (angle, range) in &view.beams {
        let (s, c) = (yaw + angle).sin_cos();
        let end = range.unwrap_or(view.reach);
        // On until just before the return: a wall there may be the one seen.
        // A beam along a wall brushes its rough edge: what is in its way
        // must be as wide as the lines either side of it.
        let met = [0.0, ASIDE_M, -ASIDE_M]
            .map(|a| met(map, free, [x - a * s, y + a * c], (s, c), end - 0.25));
        let met = if met.contains(&None) {
            None
        } else {
            Some(!met.contains(&Some(false)))
        };
        match (met, range) {
            // Off what the map knows: nobody can say.
            (Some(false), _) => t.against += 0.5 * NEARER,
            (Some(true), _) => {
                t.against += BEYOND;
                t.impossible += 1.0;
            }
            (None, None) => t.explained += 1.0,
            (None, Some(r)) => {
                let d = map.distance(x + r * c, y + r * s);
                // Full marks on the wall, none 0.2 m off it.
                let on = (1.0 - (d - 0.05).max(0.0) / 0.15).max(0.0);
                t.against += NEARER * (1.0 - on);
                t.explained += on;
                t.on_walls += on;
            }
        }
    }
    let n = view.beams.len() as f64;
    Told {
        against: t.against * BEAMS / n,
        explained: t.explained / n,
        impossible: t.impossible / n,
        on_walls: t.on_walls / view.beams.iter().filter(|b| b.1.is_some()).count().max(1) as f64,
    }
}

/// What is on the way from `at` for `far`: Some(true): a wall; Some(false):
/// what the map does not know.
fn met(
    map: &Relocaliser,
    free: &[bool],
    at: [f64; 2],
    (s, c): (f64, f64),
    far: f64,
) -> Option<bool> {
    let mut r = 0.0;
    while r < far {
        let (x, y) = (at[0] + r * c, at[1] + r * s);
        let Some(k) = map.cell(x, y) else {
            return Some(false);
        };
        let d = map.distance(x, y);
        if d == 0.0 || !free[k] {
            return Some(d == 0.0);
        }
        r += (d - 0.08).max(0.03);
    }
    None
}

/// The map's distances at one size of block: the least over a block and the
/// next, both ways; and whether the robot could stand in the block.
struct Level {
    /// Cells a side.
    side: usize,
    width: usize,
    height: usize,
    least: Vec<u8>,
    stands: Vec<bool>,
}

impl Level {
    fn finest(map: &Relocaliser, free: &[bool]) -> (Self, Vec<u8>) {
        let (w, h) = map.size();
        let (width, height) = (w.div_ceil(FINEST), h.div_ceil(FINEST));
        let mut one = vec![u8::MAX; width * height];
        let mut stands = vec![false; width * height];
        for j in 0..h {
            for i in 0..w {
                let (k, b) = (j * w + i, j / FINEST * width + i / FINEST);
                one[b] = one[b].min(map.millimetres()[k]);
                stands[b] |= free[k] && f64::from(map.millimetres()[k]) >= CLEAR_M * 1000.0;
            }
        }
        let level = Self::with_next(FINEST, width, height, one.clone(), stands);
        (level, one)
    }

    fn coarser(&self, one: &[u8]) -> (Self, Vec<u8>) {
        let (width, height) = (self.width.div_ceil(2), self.height.div_ceil(2));
        let mut less = vec![u8::MAX; width * height];
        let mut stands = vec![false; width * height];
        for j in 0..self.height {
            for i in 0..self.width {
                let (k, b) = (j * self.width + i, j / 2 * width + i / 2);
                less[b] = less[b].min(one[k]);
                stands[b] |= self.stands[k];
            }
        }
        let level = Self::with_next(2 * self.side, width, height, less.clone(), stands);
        (level, less)
    }

    fn with_next(
        side: usize,
        width: usize,
        height: usize,
        one: Vec<u8>,
        stands: Vec<bool>,
    ) -> Self {
        let mut least = one;
        // In place: what comes after is not changed yet.
        for j in 0..height {
            for i in 0..width {
                let k = j * width + i;
                let mut d = least[k];
                if i + 1 < width {
                    d = d.min(least[k + 1]);
                }
                if j + 1 < height {
                    d = d.min(least[k + width]);
                    if i + 1 < width {
                        d = d.min(least[k + width + 1]);
                    }
                }
                least[k] = d;
            }
        }
        Self {
            side,
            width,
            height,
            least,
            stands,
        }
    }

    /// At most the cost of the points (cells, from the robot) with the robot
    /// anywhere in block (i, j), as a sum; or None once over `most`.
    fn cost(&self, points: &[[i32; 2]], i: usize, j: usize, most: u32) -> Option<u32> {
        let mut sum = 0;
        for some in points.chunks(8) {
            for p in some {
                let (x, y) = (p[0] + i as i32, p[1] + j as i32);
                // From one block before the map's first, the next is on it.
                let (cx, cy) = (x.max(0) as usize, y.max(0) as usize);
                let on = x >= -1 && y >= -1 && cx < self.width && cy < self.height;
                sum += if on {
                    u32::from(self.least[cy * self.width + cx]).min(AT_MOST)
                } else {
                    AT_MOST
                };
            }
            if sum > most {
                return None;
            }
        }
        Some(sum)
    }
}

/// The places the points fit, the best first: at most `PLACES`.
fn search(map: &Relocaliser, free: &[bool], points: &[[f64; 2]]) -> Vec<Pose> {
    let res = map.resolution();
    let every = points.len().div_ceil(90).max(1);
    let some: Vec<_> = points.iter().step_by(every).copied().collect();
    let n = some.len() as f64;
    // Headings so close that most returns move by 0.1 m at most.
    let mut far: Vec<f64> = some.iter().map(|p| p[0].hypot(p[1])).collect();
    far.sort_by(f64::total_cmp);
    let step = (0.2 / far[far.len() * 7 / 10]).clamp(0.6f64.to_radians(), 4f64.to_radians());
    let turns = (std::f64::consts::TAU / step).ceil() as usize;

    let (finest, mut one) = Level::finest(map, free);
    let mut levels = vec![finest];
    while levels.len() < LEVELS {
        let (next, less) = levels[levels.len() - 1].coarser(&one);
        levels.push(next);
        one = less;
    }
    let top = &levels[LEVELS - 1];
    // Per heading, the points in blocks of every level.
    let turned = |t: usize| {
        let yaw = t as f64 * std::f64::consts::TAU / turns as f64;
        let base: Vec<_> = placed(&some, [0.0, 0.0, yaw]).collect();
        let blocks = levels.iter().map(|l| {
            let side = l.side as f64 * res;
            let at = |v: f64| (v / side).floor() as i32;
            base.iter().map(|p| [at(p[0]), at(p[1])]).collect()
        });
        (yaw, blocks.collect::<Vec<Vec<[i32; 2]>>>(), base)
    };
    let turned: Vec<_> = (0..turns).map(turned).collect();
    let worst = (WORST * 1000.0 * n) as u32;
    let mut todo: Vec<(u32, usize, usize, usize)> = Vec::new();
    for (t, (_, blocks, _)) in turned.iter().enumerate() {
        for j in 0..top.height {
            for i in 0..top.width {
                if top.stands[j * top.width + i] {
                    let cost = top.cost(&blocks[LEVELS - 1], i, j, worst);
                    todo.extend(cost.map(|c| (c, t, i, j)));
                }
            }
        }
    }
    todo.sort_unstable();

    let mut found = Found {
        places: Vec::new(),
        most: worst,
        behind: (BEHIND * 1000.0 * n) as u32,
        worst,
    };
    let origin = map.origin();
    let mut stack: Vec<(u32, usize, usize, usize)> = Vec::new();
    for (cost, t, i, j) in todo {
        if cost > found.most {
            break;
        }
        let (yaw, blocks, base) = &turned[t];
        stack.push((cost, LEVELS - 1, i, j));
        while let Some((cost, l, i, j)) = stack.pop() {
            if cost > found.most {
                continue;
            }
            if l == 0 {
                let side = FINEST as f64 * res;
                let x = origin[0] + (i as f64 + 0.5) * side;
                let y = origin[1] + (j as f64 + 0.5) * side;
                let mm = |p: &[f64; 2]| (1000.0 * map.distance(p[0] + x, p[1] + y)) as u32;
                let cost = base.iter().map(|p| mm(p).min(AT_MOST)).sum();
                found.add(cost, [x, y, *yaw]);
                continue;
            }
            let finer = &levels[l - 1];
            let from = stack.len();
            for (i, j) in [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(a, b)| (2 * i + a, 2 * j + b)) {
                let on = i < finer.width && j < finer.height;
                if on && finer.stands[j * finer.width + i] {
                    let cost = finer.cost(&blocks[l - 1], i, j, found.most);
                    stack.extend(cost.map(|c| (c, l - 1, i, j)));
                }
            }
            // The most promising last: it is taken first.
            stack[from..].sort_unstable_by(|a, b| b.cmp(a));
        }
    }
    found.places.sort_unstable_by_key(|p| p.0);
    let most = found.most;
    let good = found.places.into_iter().filter(|p| p.0 <= most);
    good.take(PLACES).map(|p| p.1).collect()
}

struct Found {
    places: Vec<(u32, Pose)>,
    /// Nothing that costs more is kept.
    most: u32,
    behind: u32,
    worst: u32,
}

impl Found {
    fn add(&mut self, cost: u32, at: Pose) {
        if cost > self.most {
            return;
        }
        match self.places.iter_mut().find(|p| near(p.1, at)) {
            Some(p) if cost < p.0 => *p = (cost, at),
            Some(_) => return,
            None => self.places.push((cost, at)),
        }
        self.worst = self.worst.min(cost + self.behind);
        self.most = self.worst;
        if self.places.len() >= 2 * PLACES {
            self.places.sort_unstable_by_key(|p| p.0);
            self.places.truncate(PLACES);
        }
        if self.places.len() >= PLACES {
            let most = self.places.iter().map(|p| p.0).max();
            self.most = self.most.min(most.unwrap_or(self.most));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: (usize, usize) = (160, 120);

    /// A 7 m x 5 m room at 5 cm, bare or with things in it.
    fn room(things: bool) -> (Relocaliser, Vec<bool>) {
        let wall = |i: usize, j: usize| {
            let edge = (i == 10 || i == 150) && (10..=110).contains(&j)
                || (j == 10 || j == 110) && (10..=150).contains(&i);
            let thing = (100..112).contains(&i) && (30..38).contains(&j)
                || (11..40).contains(&i) && (80..84).contains(&j);
            edge || things && thing
        };
        let (w, h) = SIZE;
        let at = |k: usize| (k % w, k / w);
        let map = Relocaliser::new(
            (0..w * h).filter(|k| wall(at(*k).0, at(*k).1)),
            SIZE,
            0.05,
            [0.0, 0.0],
        );
        let inside = |(i, j): (usize, usize)| {
            (10..=150).contains(&i) && (10..=110).contains(&j) && !wall(i, j)
        };
        (map, (0..w * h).map(|k| inside(at(k))).collect())
    }

    /// A 6 m laser at `at`, a beam a degree.
    fn view(map: &Relocaliser, at: Pose, odom: Pose) -> View {
        let ray = |k: usize| {
            let (s, c) = (at[2] + (k as f64).to_radians()).sin_cos();
            let hit = (0..600)
                .map(|n| f64::from(n) * 0.01)
                .find(|r| map.distance(at[0] + r * c, at[1] + r * s) == 0.0);
            hit.map_or(f32::INFINITY, |r| r as f32)
        };
        let ranges: Vec<f32> = (0..360).map(ray).collect();
        View::new(&ranges, (0.0, 1f64.to_radians(), 6.0), [0.0; 3], odom)
    }

    #[test]
    fn anywhere_in_a_room_with_things_in_it_it_is_found() {
        let (map, free) = room(true);
        for at in [[2.0, 2.0, 0.3], [6.5, 4.0, -2.0], [1.5, 5.0, 3.0]] {
            let said = Locator::default().look(&map, &free, view(&map, at, [0.0; 3]));
            let Answer::Here(p) = said else {
                panic!("{at:?}: {said:?}");
            };
            let off = (p[0] - at[0]).hypot(p[1] - at[1]);
            assert!(
                off < 0.06 && wrap(p[2] - at[2]).abs() < 0.04,
                "{at:?}: {p:?}"
            );
        }
    }

    #[test]
    fn a_room_the_same_turned_half_round_is_not_guessed_at() {
        let (map, free) = room(false);
        let mut l = Locator::default();
        for k in 0..5 {
            let on = f64::from(k) * 0.5;
            let odom = [on, 0.0, 0.0];
            assert!(l.wants(odom));
            let said = l.look(&map, &free, view(&map, [2.0 + on, 2.0, 0.0], odom));
            assert_eq!(said, Answer::Unsure(2), "{k}");
        }
    }

    #[test]
    fn a_room_not_on_the_map_is_nowhere() {
        let ((map, free), (other, _)) = (room(true), room(false));
        let small = |v: View| View {
            beams: v
                .beams
                .iter()
                .map(|(a, r)| (*a, r.map(|r| 0.6 * r)))
                .collect(),
            ..v
        };
        let seen = small(view(&other, [4.0, 3.0, 0.5], [0.0; 3]));
        assert_eq!(
            Locator::default().look(&map, &free, seen),
            Answer::Unsure(0)
        );
    }

    #[test]
    fn it_goes_where_there_is_room() {
        let mut turning = 0.0;
        assert!(about(&[[3.0, 0.0]], 0.2, &mut turning)[0] > 0.1);
        // A wall ahead, and one to the left: it turns right, and on.
        let walls: Vec<_> = (-10..10)
            .flat_map(|k| [[0.4, 0.1 * f64::from(k)], [0.1 * f64::from(k), 0.5]])
            .collect();
        let v = about(&walls, 0.2, &mut turning);
        assert!(v[0] == 0.0 && v[2] < 0.0, "{v:?}");
        assert_eq!(about(&[[0.8, 0.0]], 0.2, &mut turning), v);
    }
}
