//! People on a scan taken at shin height: two legs each, walking.
//!
//! A leg is the circle of `LEG_M` through a piece of the scan (cut where the
//! range jumps: one leg before the other) that keeps out of the beams that
//! went by (`sense::fit_gaps`). Two legs within a step of each other are a
//! person, between them; who walks swings one forward as the other goes
//! back, so that the middle goes as they do. A leg alone hides the other,
//! or something else does: the person is about there, and less surely.

use glam::DVec3;

use super::{fit_gaps, Laser};

/// A leg's radius (m).
const LEG_M: f64 = 0.06;
/// Neighbouring beams further apart than this meet different legs (m).
const JUMP_M: f64 = 0.1;
/// Wider than this is both legs side by side, or no leg (m).
const WIDE_M: f64 = 0.17;
/// Wider than this is a body (m), if it is as round as one, to so much (m).
const BODY_WIDE_M: f64 = 0.28;
const ROUND_M: f64 = 0.03;
/// The furthest apart someone's legs are (m).
const STEP_M: f64 = 0.55;
/// How far off the middle of two legs is, and someone of whom one shows (m).
const PAIR_SIGMA_M: f64 = 0.04;
const ALONE_SIGMA_M: f64 = 0.3;

fn width(piece: &[DVec3]) -> f64 {
    piece[0].distance(piece[piece.len() - 1])
}

/// The clusters, cut where the range jumps.
fn pieces(clusters: &[Vec<DVec3>]) -> impl Iterator<Item = &[DVec3]> {
    clusters
        .iter()
        .flat_map(|c| c.chunk_by(|a, b| a.distance(*b) < JUMP_M))
}

/// The mean of a piece, and which way is away from the laser there.
fn mean_away(piece: &[DVec3], o: DVec3) -> (DVec3, DVec3) {
    let mean = piece.iter().copied().sum::<DVec3>() / piece.len() as f64;
    (mean, (mean - o).truncate().normalize_or_zero().extend(0.0))
}

/// Whether a piece of a scan is a body's near side. Both legs beside each
/// other may be as wide, but not as round.
fn body(laser: &Laser, piece: &[DVec3], o: DVec3, ranges: &[(f64, f64)]) -> bool {
    if width(piece) <= BODY_WIDE_M {
        return false;
    }
    let (mean, away) = mean_away(piece, o);
    let start = mean + away * laser.fit_m;
    let c = fit_gaps(laser, laser.fit_m, piece, start, o, ranges);
    let off = |p: &DVec3| (p.distance(c) - laser.fit_m).powi(2);
    piece.iter().map(off).sum::<f64>() < ROUND_M * ROUND_M * piece.len() as f64
}

/// People, and how far off each is taken to be (m, standard deviation), from
/// the scan's foreground `clusters`.
pub(crate) fn people(
    laser: &Laser,
    clusters: &[Vec<DVec3>],
    o: DVec3,
    ranges: &[(f64, f64)],
) -> Vec<(DVec3, f64)> {
    let mut found = Vec::new();
    let mut legs: Vec<DVec3> = Vec::new();
    for piece in pieces(clusters) {
        let (mean, away) = mean_away(piece, o);
        if width(piece) > WIDE_M {
            found.push((mean + away * LEG_M, PAIR_SIGMA_M));
        } else {
            let start = mean + away * LEG_M * 0.8;
            legs.push(fit_gaps(laser, LEG_M, piece, start, o, ranges));
        }
    }
    let mut pairs: Vec<(f64, usize, usize)> = (0..legs.len())
        .flat_map(|i| (i + 1..legs.len()).map(move |j| (i, j)))
        .map(|(i, j)| (legs[i].distance(legs[j]), i, j))
        .filter(|p| p.0 < STEP_M)
        .collect();
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut used = vec![false; legs.len()];
    for (_, i, j) in pairs {
        if !used[i] && !used[j] {
            (used[i], used[j]) = (true, true);
            found.push(((legs[i] + legs[j]) * 0.5, PAIR_SIGMA_M));
        }
    }
    let alone = legs.iter().zip(used).filter(|(_, used)| !used);
    found.extend(alone.map(|(leg, _)| (*leg, ALONE_SIGMA_M)));
    found
}

/// Whether the laser meets legs or bodies, from what it has met.
#[derive(Default)]
pub(crate) struct Kind {
    /// How many more legs than bodies, of late.
    lead: i32,
    legs: bool,
}

impl Kind {
    /// How far ahead one must be to be taken for it, and may ever be.
    const SURE: i32 = 3;
    const MOST: i32 = 30;

    /// Counts the pieces of a scan that show whole, near enough to tell:
    /// a leg is narrow, a body wide and round. True: legs.
    pub(crate) fn told(
        &mut self,
        laser: &Laser,
        clusters: &[Vec<DVec3>],
        o: DVec3,
        ranges: &[(f64, f64)],
    ) -> bool {
        let n = ranges.len();
        for c in pieces(clusters).filter(|c| c.len() >= 3) {
            let (first, last) = (c[0], c[c.len() - 1]);
            // The beams to either side go on behind it: nothing hides it.
            let beam = |p: DVec3| {
                let a = (p - o).y.atan2((p - o).x);
                ((a - laser.angle(0)) / (laser.angle(1) - laser.angle(0))).round() as usize % n
            };
            let far = |k: usize, p: DVec3| ranges[k].0 > p.distance(o) + JUMP_M;
            if !far((beam(first) + n - 1) % n, first) || !far((beam(last) + 1) % n, last) {
                continue;
            }
            if width(c) < WIDE_M {
                self.lead += 1;
            } else if body(laser, c, o, ranges) {
                self.lead -= 1;
            }
        }
        self.lead = self.lead.clamp(-Self::MOST, Self::MOST);
        if self.lead.abs() >= Self::SURE {
            self.legs = self.lead > 0;
        }
        self.legs
    }
}

#[cfg(test)]
mod tests {
    use super::super::Senses;
    use super::*;

    /// A scan of circles (x, y, radius) in the open, seen from the origin.
    fn scan(laser: &Laser, circles: &[(f64, f64, f64)]) -> Vec<(f64, f64)> {
        (0..laser.beams)
            .map(|k| {
                let (s, c) = laser.angle(k).sin_cos();
                let hit = |&(x, y, r): &(f64, f64, f64)| {
                    let b = x * c + y * s;
                    let disc = b * b - (x * x + y * y - r * r);
                    (b > 0.0 && disc > 0.0).then(|| b - disc.sqrt())
                };
                let near = circles.iter().filter_map(hit).fold(7.0, f64::min);
                (near, 7.0)
            })
            .collect()
    }

    fn laser() -> Laser {
        Laser {
            beams: 360,
            range_m: 8.0,
            noise_m: 0.0,
            legs: false,
            fit_m: 0.2,
            fit_gaps: true,
            shins: false,
            find_shins: true,
            sigma_m: 0.03,
        }
    }

    #[test]
    fn two_legs_are_one_person_once_legs_are_what_it_meets() {
        let mut senses = Senses::with(laser());
        let legs = [(1.5, 0.15, 0.06), (1.6, -0.15, 0.06)];
        for k in 0..5 {
            let ranges = scan(&laser(), &legs);
            senses.observe(DVec3::ZERO, &ranges, f64::from(k) * 0.2);
        }
        let found = &senses.detections;
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(found[0].distance(DVec3::new(1.55, 0.0, 0.0)) < 0.03);
    }

    #[test]
    fn legs_side_by_side_are_no_body() {
        let round = |circles: &[(f64, f64, f64)]| {
            let (laser, ranges) = (laser(), scan(&laser(), circles));
            let near = |k: &usize| ranges[*k].0 < 6.0;
            let point = |k: usize| {
                let (s, c) = laser.angle(k).sin_cos();
                DVec3::new(ranges[k].0 * c, ranges[k].0 * s, 0.0)
            };
            let piece: Vec<_> = (0..laser.beams).filter(near).map(point).collect();
            assert!(width(&piece) > BODY_WIDE_M);
            body(&laser, &piece, DVec3::ZERO, &ranges)
        };
        assert!(round(&[(1.5, 0.0, 0.2)]));
        // Two people's, one behind the other two.
        let legs = [(1.45, 0.11, 0.06), (1.51, 0.0, 0.06), (1.45, -0.11, 0.06)];
        assert!(!round(&legs));
    }

    #[test]
    fn bodies_stay_bodies() {
        let mut senses = Senses::with(laser());
        let (a, b) = (DVec3::new(1.5, 0.3, 0.0), DVec3::new(1.5, -0.3, 0.0));
        for k in 0..10 {
            let ranges = scan(&laser(), &[(a.x, a.y, 0.2), (b.x, b.y, 0.2)]);
            senses.observe(DVec3::ZERO, &ranges, f64::from(k) * 0.2);
        }
        let found = &senses.detections;
        assert_eq!(found.len(), 2, "{found:?}");
        for p in [a, b] {
            assert!(found.iter().any(|d| d.distance(p) < 0.03), "{found:?}");
        }
    }
}
