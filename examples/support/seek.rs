//! Where to go to tell places apart that look alike, when lost on a map that
//! is whole: straight on, where it can walk whichever of them it is in, to
//! where what it would see there differs the most.

use glam::DVec2;

use crate::lost::Stand;

/// Ways and distances looked at (m), and what a metre has to be worth.
const WAYS: usize = 32;
const STEP_M: f64 = 0.2;
const FAR_M: f64 = 7.0;
const A_METRE: f64 = 0.03;
/// Less of a difference is none.
const WORTH: f64 = 0.05;
/// The view: beams round, so high over the ground, so far (m).
const BEAMS: usize = 40;
const HIGH_M: [f64; 2] = [0.5, 1.4];
const SIGHT_M: f64 = 8.0;
/// More than this up or down in a step, and it may be stairs (m).
const LEVEL_M: f64 = 0.04;

/// Where to, from `led`, the place taken for its own, if it may as well be at
/// one of `others`; it has to be able to walk there in the first `walks` of
/// them as well. `stand` is how high the ground is where it can stand, and
/// `top` what is there (NaN: never seen; `None`: off the map).
pub(crate) fn seek(
    led: Stand,
    others: &[Stand],
    walks: usize,
    stand: &impl Fn(DVec2) -> Option<f64>,
    top: &impl Fn(DVec2) -> Option<f64>,
) -> Option<DVec2> {
    let on = |at: &Stand, d: DVec2| at.0.truncate() + DVec2::from_angle(at.1).rotate(d);
    let view = |at: &Stand, d: DVec2, z: f64| -> Vec<Option<f64>> {
        let eye = on(at, d);
        let beam = |k: usize| {
            let way = at.1 + (k / 2) as f64 / BEAMS as f64 * std::f64::consts::TAU;
            let (way, high) = (DVec2::from_angle(way), z + HIGH_M[k % 2]);
            for r in (1..).map(|n| 0.1 * f64::from(n)) {
                let over = top(eye + way * r)?;
                if over.is_nan() {
                    return None;
                }
                if over > high || r >= SIGHT_M {
                    return Some(r);
                }
            }
            None
        };
        (0..2 * BEAMS).map(beam).collect()
    };
    let unlike = |a: &[Option<f64>], b: &[Option<f64>]| {
        let both = a.iter().zip(b).filter_map(|(a, b)| Some(((*a)?, (*b)?)));
        let (sum, n) = both.fold((0.0, 0.0), |(s, n), (a, b)| {
            (s + (a - b).abs().min(1.0), n + 1.0)
        });
        sum / f64::max(n, BEAMS as f64)
    };
    let mut best: Option<(f64, DVec2)> = None;
    for way in (0..WAYS).map(|k| k as f64 / WAYS as f64 * std::f64::consts::TAU) {
        let walked = &others[..walks.min(others.len())];
        let mut z: Vec<Option<f64>> = vec![None; 1 + others.len()];
        for k in 1..=(FAR_M / STEP_M) as i32 {
            let far = STEP_M * f64::from(k);
            let d = DVec2::from_angle(way) * far;
            let goes = std::iter::once(&led).chain(walked).zip(&mut z);
            let walks = goes.map(|(at, z)| {
                let was = z.replace(stand(on(at, d))?);
                (was.is_none_or(|was| z.is_some_and(|z| (z - was).abs() < LEVEL_M))).then_some(())
            });
            if walks.collect::<Option<Vec<()>>>().is_none() {
                break;
            }
            if k % 3 != 0 {
                continue;
            }
            let mine = view(&led, d, z[0].unwrap_or(0.0));
            let of = others.iter().zip(&z[1..]);
            let sum: f64 = of
                .map(|(at, z)| unlike(&mine, &view(at, d, z.unwrap_or(at.0.z))))
                .sum();
            let worth = sum / others.len() as f64 - A_METRE * far;
            if worth > best.map_or(WORTH, |b| b.0) {
                best = Some((worth, on(&led, d)));
            }
        }
    }
    best.map(|b| b.1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;

    /// Two bays off a corridor, alike but for a block at the end of one: from
    /// deep in either, the way to tell them apart is out into the corridor.
    #[test]
    fn it_goes_where_what_it_would_see_differs() {
        let top = |p: DVec2| {
            let on = p.x > 0.0 && p.y > 0.0 && p.x < 12.0 && p.y < 6.0;
            let bay = (1.0..3.0).contains(&p.x) || (7.0..9.0).contains(&p.x);
            let block = p.x > 9.5 && p.y > 4.0;
            let wall = !on || p.y < 4.0 && !bay || block || p.x < 0.1 || p.x > 11.9;
            Some(if wall { 2.5 } else { 0.0 })
        };
        let stand = |p: DVec2| {
            let round = (0..8).map(|k| DVec2::from_angle(f64::from(k) * 0.785) * 0.3);
            let free = round.into_iter().all(|d| top(p + d) == Some(0.0));
            free.then_some(0.0)
        };
        let at = |x: f64| (DVec3::new(x, 1.0, 0.0), 0.0);
        let to = seek(at(2.0), &[at(8.0)], 1, &stand, &top).expect("a way");
        assert!((to.x - 2.0).abs() < 1.0 && to.y > 3.5, "{to}");
        // Nothing to tell the same place from itself by.
        assert_eq!(seek(at(2.0), &[at(2.0)], 1, &stand, &top), None);
    }
}
