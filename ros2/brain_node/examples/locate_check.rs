//! How often [`brain_node::locate`] finds a robot told nothing: set down
//! anywhere on a map, seeing by a laser cast here through the map's cells
//! (1 cm of noise, a beam in 100 lost, people the map does not know), then
//! driven about.
//!
//!     cargo run --release --example locate_check MAP.yaml [REACH_M] [TRIES] [PEOPLE] [SEEN.yaml]
//!
//! `FROM=N` starts at another try, `SAY=1` tells each look. With SEEN.yaml the robot is on that map instead, and any place is wrong.

use brain_node::locate::{Answer, Locator, View};
use brain_node::map_file::{load, MapFile};
use brain_node::relocalise::Relocaliser;
use brain_node::{compose, wrap, Pose};
use std::f64::consts::TAU;
use std::time::Instant;

struct Dice(u64);

impl Dice {
    fn one(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        (z ^ (z >> 31)) as f64 / u64::MAX as f64
    }
    fn normal(&mut self) -> f64 {
        (-2.0 * (1.0 - self.one()).ln()).sqrt() * (std::f64::consts::TAU * self.one()).cos()
    }
}

fn cell(m: &MapFile, x: f64, y: f64) -> i8 {
    let i = (x - m.origin[0]) / m.resolution;
    let j = (y - m.origin[1]) / m.resolution;
    if i < 0.0 || j < 0.0 || i >= m.width as f64 || j >= m.height as f64 {
        return -1;
    }
    m.cells[j as usize * m.width + i as usize]
}

fn clear(m: &MapFile, x: f64, y: f64, r: f64) -> bool {
    let n = (r / m.resolution).ceil() as i32;
    (-n..=n).all(|a| {
        (-n..=n).all(|b| {
            cell(
                m,
                x + f64::from(a) * m.resolution,
                y + f64::from(b) * m.resolution,
            ) == 0
        })
    })
}

fn seen(m: &MapFile, at: Pose, reach: f64, people: &[[f64; 2]], dice: &mut Dice) -> Vec<f32> {
    let beam = |k: usize| {
        let a = at[2] + (k as f64).to_radians();
        let (s, c) = a.sin_cos();
        let mut r = 0.0;
        while r < reach && cell(m, at[0] + r * c, at[1] + r * s) != 100 {
            r += 0.005;
        }
        for p in people {
            let (dx, dy) = (p[0] - at[0], p[1] - at[1]);
            let (on, off) = (dx * c + dy * s, dx * s - dy * c);
            if on > 0.0 && off.abs() < 0.2 {
                r = r.min(on - (0.04 - off * off).sqrt());
            }
        }
        r
    };
    let mut noisy = |r: f64| {
        let lost = dice.one() < 0.01;
        if lost || r >= reach {
            f32::INFINITY
        } else {
            (r + 0.01 * dice.normal()) as f32
        }
    };
    (0..360).map(beam).map(&mut noisy).collect()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |k: usize, or: f64| args.get(k).map_or(or, |a| a.parse().expect("a number"));
    let (reach, tries, people) = (
        number(1, 3.5),
        number(2, 100.0) as u64,
        number(3, 0.0) as usize,
    );
    let map = load(&args[0]).expect("a map");
    let world = args.get(4).map(|p| load(p).expect("a map"));
    let elsewhere = world.is_some();
    let world = world.as_ref().unwrap_or(&map);
    let made = Instant::now();
    let walls = (0..map.cells.len()).filter(|k| map.cells[*k] >= 50);
    let fit = Relocaliser::new(
        walls,
        (map.width, map.height),
        map.resolution,
        [map.origin[0], map.origin[1]],
    );
    let free: Vec<bool> = map.cells.iter().map(|c| *c == 0).collect();
    println!("map ready in {:.0} ms", made.elapsed().as_secs_f64() * 1e3);
    let (mut first, mut later, mut never) = ([0; 2], [0; 2], 0);
    let (mut took, mut far) = (Vec::new(), Vec::new());
    let from = std::env::var("FROM").map_or(0, |v| v.parse().expect("a number"));
    for seed in from..from + tries {
        let mut dice = Dice(seed * 7919 + 1);
        let mut at: Pose = loop {
            let x = map_at(world, 0, dice.one());
            let y = map_at(world, 1, dice.one());
            if clear(world, x, y, 0.3) {
                break [x, y, wrap(TAU * dice.one())];
            }
        };
        let around: Vec<_> = (0..people)
            .map(|_| {
                let (r, a) = (0.6 + 3.0 * dice.one(), TAU * dice.one());
                [at[0] + r * a.cos(), at[1] + r * a.sin()]
            })
            .collect();
        let (mut odom, mut gone, mut turning) = ([0.0; 3], 0.0, 0.0);
        let mut l = Locator::default();
        let (mut answer, mut place) = (None, [0.0; 3]);
        while gone < 20.0 {
            if l.wants(odom) {
                let ranges = seen(world, at, reach, &around, &mut dice);
                let view = View::new(&ranges, (0.0, 1f64.to_radians(), reach), [0.0; 3], odom);
                let t = Instant::now();
                let said = l.look(&fit, &free, view);
                took.push(t.elapsed().as_secs_f64() * 1e3);
                if std::env::var_os("SAY").is_some() {
                    println!("  {seed} {gone:.1} m at {at:.2?}: {said:.2?}");
                }
                if let Answer::Here(p) = said {
                    place = p;
                    let off = (p[0] - at[0]).hypot(p[1] - at[1]);
                    answer = Some(!elsewhere && off < 0.3 && wrap(p[2] - at[2]).abs() < 0.2);
                    break;
                }
            }
            // On ahead where there is room, else round.
            let ahead = compose(at, [0.35, 0.0, 0.0]);
            let go = if turning == 0.0 && clear(world, ahead[0], ahead[1], 0.2) {
                [0.05, 0.0, 0.03 * (dice.one() - 0.5)]
            } else {
                turning = if turning == 0.0 {
                    if dice.one() < 0.5 {
                        0.1
                    } else {
                        -0.1
                    }
                } else {
                    turning
                };
                if dice.one() < 0.08 {
                    turning = 0.0;
                }
                [0.0, 0.0, turning]
            };
            at = compose(at, go);
            gone += go[0].max(0.02 * go[2].abs());
            odom = compose(odom, [go[0] * 1.02, 0.0, go[2] * 1.02]);
        }
        match answer {
            Some(right) if gone == 0.0 => first[usize::from(right)] += 1,
            Some(right) => {
                later[usize::from(right)] += 1;
                far.push(gone);
            }
            None => never += 1,
        }
        if answer == Some(false) {
            println!("  WRONG: try {seed}, after {gone:.1} m, at {at:.2?}, said {place:.2?}");
        }
    }
    took.sort_by(f64::total_cmp);
    far.sort_by(f64::total_cmp);
    let mid = |v: &[f64]| v.get(v.len() / 2).copied().unwrap_or(0.0);
    println!("{} reach {reach} people {people}: standing right {} wrong {}; moved right {} wrong {} (median {:.1} m); unsure to the end {never}; a look {:.0} ms, at most {:.0}",
        args[0].rsplit('/').next().unwrap_or(""), first[1], first[0], later[1], later[0], mid(&far), mid(&took), took.last().unwrap_or(&0.0));
}

fn map_at(m: &MapFile, axis: usize, part: f64) -> f64 {
    let n = if axis == 0 { m.width } else { m.height };
    m.origin[axis] + part * n as f64 * m.resolution
}
