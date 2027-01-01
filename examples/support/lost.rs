//! With `--place`: whether the robot is lost, and where it is then.
//!
//! Where it thinks it is right, a lidar's points lie on the heights it knows,
//! but for people: some 5 % of them hang in what should be empty air, and
//! some 60 % where it is wrong. And no beam goes through a wall, where in a
//! corner that is much like the right one some 5 % do. More than its
//! [`Limits`] of either for [`FOR_S`] and it is lost: the reply says
//! `"lost": true`, and has no plan. It looks for itself all over the map
//! then: a place that is unlike the others. Where there are some that look
//! alike it takes itself for one of them ([`Guesses`]), and goes to where they
//! do not (`seek.rs`). It is back once one has fitted for [`FOR_S`].

use glam::{DVec2, DVec3};

/// The shares of points in the air and of beams through walls that are too
/// many, and few enough again; and what one place must fit better by than
/// any more than `apart` (m) or 30 degrees off, a point on something counting
/// `on`.
pub(crate) struct Limits {
    lost: Shares,
    back: Shares,
    on: f64,
    alike: f64,
    apart: f64,
    /// Whether it has to have found itself to be back: where little is
    /// known, nothing speaks against any place.
    to_find: bool,
    /// How many clouds on to look all over again where it stands: each has
    /// other points. And how many a place has to have fitted.
    anew: u32,
    times: u32,
    /// The share of points that has to be on something, and how far a place
    /// has to fit that is not clear at one look (m).
    least: f64,
    went: f64,
}

/// On a map that is whole. People hide what stands there, and what was never
/// seen is not on it: a point on something says little.
pub(crate) const WHOLE: Limits = Limits {
    lost: Shares {
        air: 0.25,
        through: 0.03,
    },
    back: Shares {
        air: 0.15,
        through: 0.015,
    },
    on: 0.3,
    alike: 0.15,
    apart: 1.0,
    to_find: true,
    anew: 5,
    times: 10,
    least: 0.4,
    went: 1.5,
};
/// On one that is just being made: much of what it sees is not there yet.
pub(crate) const PART: Limits = Limits {
    lost: Shares {
        air: 0.3,
        through: 0.01,
    },
    back: Shares {
        air: 0.25,
        through: 0.006,
    },
    on: 1.0,
    alike: 0.25,
    // Along a wall whose ends are not known yet it may be anywhere.
    apart: 0.4,
    to_find: true,
    anew: u32::MAX,
    times: 2,
    least: 0.0,
    went: 4.0,
};
/// A beam through a wall says as much as so many points in the air.
const THROUGH: f64 = 5.0;
const FOR_S: f64 = 0.5;
/// So many of the beams may end under the floor they went through: there may
/// be a hole that is not on the map.
const HOLES: f64 = 0.3;
/// How far over all that is round it a point hangs in the air (m).
const OVER_M: f64 = 0.1;
/// Fewer points say nothing.
pub(crate) const FEWEST: usize = 200;

/// The places looked at: so far apart (m), so many ways.
const APART_M: f64 = 0.4;
const WAYS: usize = 36;
/// How many points each is looked at with, and how many are looked at well.
const GLANCE: usize = 150;
const WELL: usize = 24;
const BEAMS: usize = 500;
/// So far on (m, rad) it sees something else, and what it saw before counts
/// this much of it.
const ON_M: f64 = 0.5;
const ON_RAD: f64 = 0.35;
const KEPT: f64 = 0.8;
/// So much worse is a place with too little on it to tell, and so bad one may
/// look that it may be at all: with people round it none looks right.
const NOWHERE: f64 = 9.0;
const MAY_BE: f64 = -0.2;
/// How much better another place has to be than the one taken for its own.
const LED: f64 = 0.1;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Shares {
    pub(crate) air: f64,
    pub(crate) through: f64,
}

impl Shares {
    /// As much less as makes it doubt only what is far off.
    pub(crate) fn eased(self) -> Self {
        Self {
            air: self.air / 2.0,
            through: self.through / 5.0,
        }
    }

    /// Whether it is as few as when it is not lost.
    pub(crate) fn few(self, limits: &Limits) -> bool {
        self.air < limits.back.air && self.through < limits.back.through
    }

    /// Whether it is as many as when it is lost.
    pub(crate) fn many(self, limits: &Limits) -> bool {
        self.air > limits.lost.air || self.through > limits.lost.through
    }
}

/// The lowest and the highest of what stands round each cell of a map;
/// anything, where a top is not known (NaN).
pub(crate) struct Air {
    origin: DVec2,
    res: f64,
    size: [usize; 2],
    round: Vec<[f32; 2]>,
    /// Whether nothing is off the map; else it is only not known.
    whole: bool,
    /// On a map in the making, the tops of the walls that were seen (NaN
    /// elsewhere): a beam goes through one where it goes through that.
    walls: Vec<f32>,
}

impl Air {
    pub(crate) fn new(origin: DVec2, res: f64, size: [usize; 2], top: &[f64]) -> Self {
        let [nx, ny] = size;
        let of = |k: usize| {
            let (i, j) = (k % nx, k / nx);
            let rows = j.saturating_sub(1)..(j + 2).min(ny);
            let tops =
                rows.flat_map(|j| (i.saturating_sub(1)..(i + 2).min(nx)).map(move |i| (i, j)));
            tops.fold([f32::INFINITY, f32::NEG_INFINITY], |[lo, up], (i, j)| {
                let z = top[j * nx + i] as f32;
                if z.is_nan() {
                    [f32::NEG_INFINITY, f32::INFINITY]
                } else {
                    [lo.min(z), up.max(z)]
                }
            })
        };
        Self {
            origin,
            res,
            size,
            round: (0..nx * ny).map(of).collect(),
            whole: !top.iter().any(|z| z.is_nan()),
            walls: Vec::new(),
        }
    }

    /// Beams only go through what is one of `walls` (tops; NaN: none).
    pub(crate) fn walled(mut self, walls: Vec<f32>) -> Self {
        self.walls = walls;
        self
    }

    /// The shares of `pts` (on the map) that hang in the air, or are off a
    /// whole map, and that are on something.
    pub(crate) fn shares(&self, pts: impl Iterator<Item = DVec3>) -> (f64, f64) {
        let (mut air, mut on, mut all) = (0, 0, 0);
        for p in pts {
            all += 1;
            let Some([lo, up]) = self.round(p) else {
                air += i32::from(self.whole);
                continue;
            };
            let [lo, up] = [lo, up].map(f64::from);
            if p.z >= up + OVER_M {
                air += 1;
            } else if p.z > lo - OVER_M && up < f64::INFINITY {
                on += 1;
            }
        }
        let all = f64::from(all.max(1));
        (f64::from(air) / all, f64::from(on) / all)
    }

    /// Which cell `p` is in; `None` off the map.
    fn cell(&self, p: DVec3) -> Option<usize> {
        let q = ((p.truncate() - self.origin) / self.res).floor();
        let [nx, ny] = self.size;
        let on = q.x >= 0.0 && q.y >= 0.0 && q.x < nx as f64 && q.y < ny as f64;
        on.then(|| q.y as usize * nx + q.x as usize)
    }

    /// The lowest and the highest round where `p` is; `None` off the map.
    fn round(&self, p: DVec3) -> Option<[f32; 2]> {
        self.cell(p).map(|k| self.round[k])
    }

    /// The share of the beams from `eye` to `pts` (on the map) that go
    /// through what stands there.
    pub(crate) fn through(&self, eye: DVec3, pts: &[DVec3]) -> f64 {
        let (mut through, mut under, mut all) = (0, 0, 0);
        let solid = |p: DVec3| {
            let lo = self.round(p).map(|r| f64::from(r[0]));
            lo.is_some_and(|lo| p.z < lo - OVER_M)
        };
        let face = |p: DVec3| {
            let top = self.cell(p).and_then(|k| self.walls.get(k));
            top.is_some_and(|z| p.z < f64::from(*z) - OVER_M)
        };
        for &p in pts.iter().step_by(pts.len().div_ceil(BEAMS).max(1)) {
            all += 1;
            let steps = (p.distance(eye) / self.res) as i32;
            // Not where it ends: that is in the wall it is on.
            let mut on = (1..steps - 3).map(|k| eye.lerp(p, f64::from(k) / f64::from(steps)));
            if !self.walls.is_empty() {
                through += i32::from(on.clone().any(solid) && on.any(face));
            } else if let Some(q) = on.find(|q| solid(*q)) {
                // Into what is no higher than what it came from over:
                // through the floor, not a wall.
                let floor = |p: DVec3| self.round(p).map_or(f32::NAN, |r| r[1]);
                let was = q + (eye - p).normalize() * 3.5 * self.res;
                let level = (floor(q) - floor(was)).abs() < 0.1;
                if level {
                    under += 1;
                } else {
                    through += 1;
                }
            }
        }
        let all = f64::from(all.max(1));
        let under = f64::from(under) / all;
        f64::from(through) / all + if under > HOLES { under } else { 0.0 }
    }
}

#[derive(Default)]
pub(crate) struct Watch {
    pub(crate) lost: bool,
    /// When it last looked for itself.
    looked: Option<f64>,
    /// Whether it has found itself since it was lost.
    pub(crate) sure: bool,
    /// Since when it has been otherwise.
    since: Option<f64>,
}

impl Watch {
    /// Such `shares` of so many `points` at `t`. Whether it is lost now.
    pub(crate) fn see(&mut self, shares: Shares, points: usize, t: f64, limits: &Limits) -> bool {
        let otherwise = if self.lost {
            shares.few(limits) && (self.sure || !limits.to_find)
        } else {
            shares.many(limits)
        };
        if points < FEWEST {
            // So few say nothing, not that all is well either.
            return self.lost;
        }
        if !otherwise {
            self.since = None;
        } else if t - *self.since.get_or_insert(t) >= FOR_S - 1e-6 {
            (self.lost, self.since, self.sure) = (!self.lost, None, false);
        }
        self.lost
    }

    /// Whether to look for itself again: it takes a while.
    pub(crate) fn looks(&mut self, t: f64) -> bool {
        let looks = self.looked.is_none_or(|was| t - was >= 0.3 - 1e-6);
        if looks {
            self.looked = Some(t);
        }
        looks
    }
}

/// Where the robot stands on the map (its middle on the ground), facing.
pub(crate) type Stand = (DVec3, f64);

/// `p`, a point from the robot's middle on the ground, on the map.
pub(crate) fn from((o, yaw): Stand, p: DVec3) -> DVec3 {
    o + DVec2::from_angle(yaw).rotate(p.truncate()).extend(p.z)
}

/// Whether they are less than `m` (m) and `rad` apart.
pub(crate) fn same(a: &Stand, b: &Stand, m: f64, rad: f64) -> bool {
    let turn = DVec2::from_angle(a.1).dot(DVec2::from_angle(b.1));
    a.0.truncate().distance(b.0.truncate()) < m && turn > rad.cos()
}

/// The best of each neighbourhood among `stands`, any way round, at a glance.
pub(crate) fn likely(air: &Air, pts: &[DVec3], stands: &[DVec3]) -> Vec<Stand> {
    let few: Vec<DVec3> = (pts.iter().step_by(pts.len().div_ceil(GLANCE).max(1)))
        .copied()
        .collect();
    let ways = (0..WAYS).map(|k| k as f64 / WAYS as f64 * std::f64::consts::TAU);
    let mut all: Vec<(f64, Stand)> = stands
        .iter()
        .flat_map(|o| ways.clone().map(|yaw| (*o, yaw)))
        .map(|at| {
            let (off, on) = air.shares(few.iter().map(|p| from(at, *p)));
            (on - off, at)
        })
        .collect();
    all.sort_by(|a, b| b.0.total_cmp(&a.0));
    all.truncate(WELL * 8);
    let mut kept: Vec<Stand> = Vec::new();
    for (_, at) in all {
        if kept.len() < WELL && !kept.iter().any(|k| same(k, &at, 0.5, 0.2)) {
            kept.push(at);
        }
    }
    kept
}

/// How well what it sees fits it standing `at`.
pub(crate) fn weigh(
    air: &Air,
    (eye, pts): (DVec3, &[DVec3]),
    at: Stand,
    limits: &Limits,
) -> (f64, Shares, Stand) {
    let seen: Vec<DVec3> = pts.iter().map(|p| from(at, *p)).collect();
    let (off, on) = air.shares(seen.iter().copied());
    let through = air.through(from(at, eye), &seen);
    let shares = Shares { air: off, through };
    let known = if on < limits.least { NOWHERE } else { 0.0 };
    (limits.on * on - off - THROUGH * through - known, shares, at)
}

/// A place it may be, how well that has fitted before it went on from there
/// and now, and how often.
struct Guess {
    at: Stand,
    was: f64,
    now: f64,
    times: u32,
    fits: bool,
    /// How far it has gone from where it first was that, and fitted (m).
    went: f64,
    /// Whether it is taken for the one, till another is clearly better.
    led: bool,
}

impl Guess {
    fn sum(&self) -> f64 {
        self.was + self.now
    }
}

/// Where it may be while it is lost and driven about: one room may look like
/// another, but not all of the way from there.
#[derive(Default)]
pub(crate) struct Guesses {
    all: Vec<Guess>,
    /// Where its odometry had it the last time, and when it last had gone on.
    told: Option<Stand>,
    from: Option<Stand>,
    /// How many clouds ago it looked all over.
    seen: u32,
}

impl Guesses {
    /// It is `told` now, by its odometry, and sees something else. `find`
    /// lists all places likely, `weigh` puts one right and says how well it
    /// fits, and whether well enough. Where it is, once that is clear.
    pub(crate) fn see(
        &mut self,
        told: Stand,
        limits: &Limits,
        find: impl Fn() -> Vec<Stand>,
        weigh: impl Fn(Stand) -> (f64, bool, Stand),
    ) -> Option<Stand> {
        // Standing still it sees the same again: that tells nothing more.
        let on = self.from.is_none_or(|f| !same(&f, &told, ON_M, ON_RAD));
        self.seen += 1;
        let anew = on || self.seen >= limits.anew;
        let last = self.told.replace(told).unwrap_or(told);
        let far = last.0.distance(told.0);
        let new = self.all.iter().map(|g| g.was).fold(f64::INFINITY, f64::min);
        for g in &mut self.all {
            if on {
                g.was = KEPT * (g.was + g.now);
            }
            let there = carried(g.at, last, told);
            let (now, fits, at) = weigh(there);
            let stays = same(&at, &there, 0.3, 0.1);
            if !stays && limits.anew < u32::MAX {
                // The fit slipped, for once maybe.
                (g.at, g.times) = (there, g.times / 2);
                continue;
            }
            (g.at, g.now, g.fits, g.times) = (at, now, fits, if stays { g.times + 1 } else { 0 });
            g.went = if fits { g.went + far } else { 0.0 };
        }
        self.all.retain(|g| g.times > 0);
        if on {
            self.from = Some(told);
        }
        if anew {
            self.seen = 0;
            let new = if new.is_finite() { KEPT * new } else { 0.0 };
            for at in find() {
                let (now, fits, at) = weigh(at);
                if !self.all.iter().any(|g| same(&g.at, &at, limits.apart, 0.2)) {
                    self.all.push(Guess {
                        at,
                        was: new,
                        now,
                        times: 1,
                        fits,
                        went: 0.0,
                        led: false,
                    });
                }
            }
        }
        self.all.sort_by(|a, b| b.sum().total_cmp(&a.sum()));
        self.all.truncate(WELL);
        let best = self.all.first()?;
        let clear = |of: &dyn Fn(&Guess) -> f64| {
            let alike = |g: &Guess| {
                of(g) > of(best) - limits.alike && !same(&g.at, &best.at, limits.apart, 0.5)
            };
            !self.all.iter().any(alike)
        };
        // At one look, or for as far as another place that looks like it
        // would not go on doing so.
        let clear = best.fits
            && best.times >= limits.times
            && (clear(&|g| g.now) || best.went >= limits.went && clear(&Guess::sum));
        let at = clear.then_some(best.at);
        if clear {
            *self = Self::default();
        }
        at
    }

    /// The place to take for its own till that is clear: the best one, or
    /// `own`, where it was, if that is about as good.
    pub(crate) fn led(&mut self, own: Option<Stand>) -> Option<Stand> {
        let best = self.all.iter().find(|g| g.now > MAY_BE)?.sum();
        let led = |g: &Guess| g.led && g.now > MAY_BE && g.sum() > best - LED;
        if !self.all.iter().any(led) {
            self.all.iter_mut().for_each(|g| g.led = false);
            let near = |g: &Guess| own.is_some_and(|own| same(&g.at, &own, 0.5, 0.2));
            let own = |g: &Guess| near(g) && g.now > MAY_BE && g.sum() > best - LED;
            let k = self.all.iter().position(own);
            let k = k.or_else(|| self.all.iter().position(|g| g.now > MAY_BE))?;
            self.all[k].led = true;
        }
        self.all.iter().find(|g| g.led).map(|g| g.at)
    }

    /// Whether no other place fits what it sees now much better than one
    /// that fits so well.
    pub(crate) fn none_beats(&self, now: f64) -> bool {
        !self.all.iter().any(|g| g.now > now + LED)
    }

    /// The others it may be as well, the best first.
    pub(crate) fn others(&self, limits: &Limits) -> Vec<Stand> {
        let Some(led) = self.all.iter().find(|g| g.led) else {
            return Vec::new();
        };
        let others = || {
            let other = |g: &&Guess| !same(&g.at, &led.at, limits.apart, 0.5);
            self.all.iter().filter(|g| g.now > MAY_BE).filter(other)
        };
        let like: Vec<Stand> = others()
            .filter(|g| g.sum() > led.sum() - 2.0 * limits.alike)
            .map(|g| g.at)
            .collect();
        if like.is_empty() {
            // Not clear yet all the same: from the next best.
            return others().take(1).map(|g| g.at).collect();
        }
        like
    }

    /// Its odometry is put right: what it `told` is `at` from now on.
    pub(crate) fn put(&mut self, told: Stand, at: Stand) {
        self.from = self.from.map(|f| carried(at, told, f));
        self.told = Some(at);
    }
}

/// Where it is that was `at` and by its odometry went from `last` to `told`.
pub(crate) fn carried(at: Stand, last: Stand, told: Stand) -> Stand {
    let turn = at.1 - last.1;
    let went = DVec2::from_angle(turn).rotate((told.0 - last.0).truncate());
    (at.0 + went.extend(0.0), told.1 + turn)
}

/// How far apart to stand to look, in cells of `res`.
pub(crate) fn every(res: f64) -> usize {
    (APART_M / res).round().max(1.0) as usize
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lost_after_half_a_second_of_points_in_the_air_and_back_as_long_after() {
        let mut watch = Watch::default();
        let see = |watch: &mut Watch, air: f64, k: i32| {
            let shares = Shares { air, through: 0.0 };
            watch.see(shares, 1000, 0.1 * f64::from(k), &WHOLE)
        };
        assert!(!(0..10).any(|k| see(&mut watch, 0.1, k)));
        // Someone right in front, for a moment.
        assert!(!(10..14).any(|k| see(&mut watch, 0.5, k)) && !see(&mut watch, 0.1, 14));
        let lost: Vec<i32> = (15..25).filter(|k| see(&mut watch, 0.6, *k)).collect();
        assert_eq!(lost, (20..25).collect::<Vec<_>>());
        // That it looks right is not enough: another place may as well.
        assert!((25..35).all(|k| see(&mut watch, 0.05, k)));
        watch.sure = true;
        let lost: Vec<i32> = (35..45).filter(|k| see(&mut watch, 0.05, *k)).collect();
        assert_eq!(lost, (35..40).collect::<Vec<_>>());
        let through = Shares {
            air: 0.0,
            through: 0.05,
        };
        assert!(!watch.see(through, 10, 9.0, &WHOLE) && !watch.see(through, 10, 10.0, &WHOLE));
        assert!(!watch.see(through, 1000, 11.0, &WHOLE) && watch.see(through, 1000, 12.0, &WHOLE));
    }

    /// A room of 6 by 4 m, seen from (1.4, 1.4) facing 40 degrees; with a
    /// wall in it that makes it unlike itself the other way round, and not.
    #[test]
    fn it_finds_the_one_place_that_looks_like_this_or_none() {
        for block in [true, false] {
            let top: Vec<f64> = (0..60 * 40)
                .map(|k| (k % 60, k / 60))
                .map(|(i, j)| {
                    let wall = i == 0 || j == 0 || i == 59 || j == 39;
                    let block = block && (30..33).contains(&i) && j > 25;
                    if wall {
                        2.5
                    } else {
                        2.0 * f64::from(block)
                    }
                })
                .collect();
            let air = Air::new(DVec2::ZERO, 0.1, [60, 40], &top);
            let true_one = (DVec3::new(1.4, 1.4, 0.0), 40_f64.to_radians());
            let mut pts = Vec::new();
            for (a, b) in (0..180).flat_map(|a| (-4..8).map(move |b| (a, b))) {
                let way = DVec2::from_angle(f64::from(a) * 0.035);
                for r in (1..800).map(|r| 0.01 * f64::from(r)) {
                    let q = true_one.0.truncate() + way * r;
                    let z = 0.4 + 0.1 * f64::from(b) * r;
                    let k = (q.y * 10.0) as usize * 60 + (q.x * 10.0) as usize;
                    if z <= top[k] {
                        let back = DVec2::from_angle(-true_one.1).rotate(way * r);
                        pts.push(back.extend(z));
                        break;
                    }
                    if z > 2.5 {
                        break;
                    }
                }
            }
            let stands: Vec<DVec3> = (0..60 * 40)
                .filter(|k| k % 60 % 4 == 2 && k / 60 % 4 == 2 && top[*k] == 0.0)
                .map(|k| DVec3::new((k % 60) as f64 / 10.0, (k / 60) as f64 / 10.0, 0.0))
                .collect();
            let mut guesses = Guesses::default();
            let found = (0..20).find_map(|_| {
                guesses.see(
                    (DVec3::ZERO, 0.0),
                    &WHOLE,
                    || likely(&air, &pts, &stands),
                    |at| {
                        let (now, shares, at) = weigh(&air, (DVec3::Z * 0.4, &pts), at, &WHOLE);
                        (now, shares.few(&WHOLE), at)
                    },
                )
            });
            // Not clear: it is taken for one of the two, the other is known of.
            let led = guesses.led(None);
            assert!(block || led.is_some() && !guesses.others(&WHOLE).is_empty());
            assert_eq!(found.is_some(), block, "{found:?}");
            if let Some((o, yaw)) = found {
                assert!(o.distance(true_one.0) < 0.5 && (yaw - true_one.1).abs() < 0.2);
            }
        }
    }
}
