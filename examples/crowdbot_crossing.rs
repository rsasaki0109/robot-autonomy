//! Planning among a real street crowd: the THÖR crossings, replayed in
//! CrowdBot_v2's markets.
//!
//! - **Data:** CrowdBot_v2 (Zenodo record 17694140, CC BY 4.0): the Qolo
//!   robot driving through Lausanne's markets, with the
//!   people around it as its 3D lidar detector and tracker saw them
//!   (`scripts/crowdbot_tracks.py` reduces them to 2D tracks at 2.5 Hz,
//!   with Qolo's own path). About 25 people within 7 m of the robot at any
//!   time, against THÖR's 9 or 10 in a room. These tracks are a detector's
//!   output, not hand labels: they break and change hands, and a pole may
//!   be a person.
//! - **The space:** as in THÖR, where people walked (every 0.4 m cell
//!   within 0.3 m of a track), and where Qolo drove; the rest is a wall.
//! - **Crossings:** every 2 s of a sequence (from 2 s in, while 30 s of
//!   it remain), a robot (0.25 m radius, 1 m/s) starts where Qolo is and
//!   goes where Qolo was once it had driven `GOAL_M` further: Qolo's own
//!   way through the crowd, among the people it met. Crossings that start
//!   in contact with someone are left out. Replanning every 0.4 s and
//!   executing against the recording, as `thor_crossing` does; with
//!   `--react`, people step aside (`support/thor.rs`, `Reaction`) as on
//!   THÖR; with `--react-crowd`, as `--fit` found people here do.
//! - **Navigators:** `static` (people standing where they are, as a
//!   costmap has them), `cv` (constant-velocity forecast), both on the same
//!   `SpaceTimeAstar`, and `nav2` (costmap, A*, DWA; `support/nav2.rs`).
//!   `qolo` is Qolo itself as driven, at its own pace, measured the same
//!   way, as if it were 0.25 m in radius: how close the real robot came to
//!   people (its "collisions" are how tight the crowd was, and how noisy
//!   the tracks). `anticipate` is `cv` with each person stepping aside
//!   for the robot's last plan as `--fit` found (`support/thor.rs`,
//!   `step_aside`); `aside` is `cv` whose search itself knows people step
//!   aside as `--fit` found, branch by branch (robot_navigation's
//!   `SpaceTimeAstar::step_aside`, the reaction's look-ahead left out).
//! - `--fit`: learn how these people make room for a robot. A robot
//!   drives Qolo's path 2 s later or earlier, or 0.5 m to either side,
//!   among people who react to it (`Reaction`, each setting of a grid of
//!   strength, range and look-ahead); the setting under which it gets the
//!   room the real crowd gave Qolo (the 5th to 50th percentile of the
//!   clearance to the nearest person) wins, and is checked on shifts of
//!   1 and 4 s and 1 m. Then the same with Qolo's influence taken out of the
//!   tracks first (`unreact`).
//! - `--shifted`: Qolo's own crossings, 1 to 4 s later or earlier along
//!   its path, or 0.5 m to its left: the people made room for Qolo, there
//!   and then, and a replay keeps that room where Qolo was; next to it,
//!   the same with people reacting as `--fit` found.
//! - `--tracked` (`--features navigation,perception`): also `tracked`,
//!   the forecast planner on what a simulated laser sees and its tracker
//!   follows (`support/sense.rs`, as `thor_crossing --tracked`).
//! - `THOR_SPEED` and `NAV2_SPEED` set the robot's top speed (1 m/s);
//!   `THOR_SLOW_S` slows `static`, `cv`, `anticipate` and `aside` near people
//!   (`thor_crossing`).
//!
//! ```bash
//! python3 scripts/crowdbot_tracks.py DATA data/crowdbot
//! # or with broken tracks joined up again:
//! python3 scripts/crowdbot_tracks.py DATA data/crowdbot_stitched --stitch
//! cargo run --release --example crowdbot_crossing --features navigation -- data/crowdbot [--react | --react-crowd] [--outcomes FILE]
//! # Qolo's own crossings driven a little later, earlier or to the side:
//! cargo run --release --example crowdbot_crossing --features navigation -- data/crowdbot --shifted
//! # learn how people make room for a robot:
//! cargo run --release --example crowdbot_crossing --features navigation -- data/crowdbot --fit
//! ```

use std::collections::BTreeMap;

use glam::DVec3;

#[path = "support/nav2.rs"]
mod nav2;
#[cfg(feature = "perception")]
#[path = "support/sense.rs"]
mod sense;
#[path = "support/thor.rs"]
mod thor;

use thor::{
    episode, episode_nav2, episode_reactive, episode_with, free_space, room, Anticipate, Reaction,
    Run, FRAME_DT_S, PED_RADIUS_M, ROBOT_RADIUS_M,
};

/// How far along Qolo's path the goal is.
const GOAL_M: f64 = 10.0;
/// A crossing every this many seconds.
const EVERY_S: f64 = 2.0;
/// Recording a crossing needs after its start.
const NEEDS_S: f64 = 30.0;

/// (collided, reached, time, min clearance).
type Outcome = (bool, bool, f64, f64);
/// (index, start time, start, goal, Qolo's arrival time).
type Crossing = (usize, f64, DVec3, DVec3, f64);
/// Qolo's path: (time, position).
type Path = Vec<(f64, DVec3)>;

#[derive(Clone, Copy, Debug, Default)]
struct Tally {
    episodes: usize,
    collided: usize,
    reached: usize,
    time_s: f64,
    min_clearance_m: f64,
}

fn load_qolo(text: &str) -> Vec<(f64, DVec3)> {
    text.lines()
        .skip(1)
        .filter_map(|l| {
            let f: Vec<f64> = l.split(',').filter_map(|v| v.parse().ok()).collect();
            (f.len() == 3).then(|| (f[0], DVec3::new(f[1], f[2], 0.0)))
        })
        .collect()
}

/// Qolo at `t`, interpolated.
fn qolo_at(path: &[(f64, DVec3)], t: f64) -> DVec3 {
    let i = path.partition_point(|p| p.0 <= t).clamp(1, path.len() - 1);
    let (a, b) = (path[i - 1], path[i]);
    a.1.lerp(b.1, ((t - a.0) / (b.0 - a.0).max(1e-9)).clamp(0.0, 1.0))
}

/// The crossings of a sequence: (index, start time, start, goal, Qolo's
/// arrival time).
fn crossings(run: &Run, path: &[(f64, DVec3)]) -> (Vec<Crossing>, usize) {
    let end = path.last().map_or(0.0, |p| p.0).min(run.end_s);
    let mut out = Vec::new();
    let mut in_contact = 0;
    let mut t0 = 5.0 * FRAME_DT_S;
    while t0 + NEEDS_S <= end {
        let start = qolo_at(path, t0);
        let mut along = 0.0;
        let mut last = start;
        let arrival = path.iter().filter(|p| p.0 > t0).find(|p| {
            along += last.distance(p.1);
            last = p.1;
            along >= GOAL_M
        });
        if let Some(&(ta, goal)) = arrival {
            let contact = run
                .present(t0)
                .iter()
                .any(|q| q.distance(start) <= ROBOT_RADIUS_M + PED_RADIUS_M);
            if contact {
                in_contact += 1;
            } else {
                out.push((out.len() + in_contact, t0, start, goal, ta));
            }
        }
        t0 += EVERY_S;
    }
    (out, in_contact)
}

/// Qolo as driven from `t0` to `ta`: (collided, reached, time, min clearance).
fn as_driven(run: &Run, path: &[(f64, DVec3)], t0: f64, ta: f64) -> Outcome {
    shifted(run, path, t0, ta, 0.0, 0.0)
}

/// [`as_driven`], Qolo `lag_s` later along its path (earlier if negative)
/// and `side_m` to its left.
fn shifted(run: &Run, path: &[(f64, DVec3)], t0: f64, ta: f64, lag_s: f64, side_m: f64) -> Outcome {
    let mut min_clear = f64::INFINITY;
    let mut t = t0;
    while t <= ta + 1e-9 {
        let at = t - lag_s;
        let heading = (qolo_at(path, at + 0.4) - qolo_at(path, at - 0.4)).normalize_or_zero();
        let q = qolo_at(path, at) + DVec3::new(-heading.y, heading.x, 0.0) * side_m;
        for p in run.present(t) {
            min_clear = min_clear.min(q.distance(p) - ROBOT_RADIUS_M - PED_RADIUS_M);
        }
        t += FRAME_DT_S / 8.0;
    }
    (min_clear <= 0.0, true, ta - t0, min_clear)
}

#[allow(clippy::too_many_lines)]
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let data = args.get(1).map_or("data/crowdbot", String::as_str);
    let react = if args.iter().any(|a| a == "--react-crowd") {
        Some(crowd_reaction())
    } else {
        args.iter().any(|a| a == "--react").then(Reaction::default)
    };
    if let Some(r) = react {
        println!("people react to the robot: {r:?}");
    }
    let outcomes_path = args
        .iter()
        .position(|a| a == "--outcomes")
        .and_then(|i| args.get(i + 1));
    let mut methods = vec!["qolo", "static", "cv", "nav2", "anticipate", "aside"];
    if args.iter().any(|a| a == "--tracked") {
        methods.push("tracked");
    }
    let methods = methods;
    let mut seqs: Vec<String> = std::fs::read_dir(data)
        .expect("data dir")
        .filter_map(|e| {
            let name = e.ok()?.file_name().into_string().ok()?;
            let seq = name.strip_suffix(".csv")?;
            (!seq.ends_with("_qolo")).then(|| seq.to_string())
        })
        .collect();
    seqs.sort();
    if args.iter().any(|a| a == "--fit") {
        fit(data, &seqs);
        return;
    }
    if args.iter().any(|a| a == "--shifted") {
        shifts(data, &seqs);
        return;
    }
    let mut totals: BTreeMap<&str, Tally> = BTreeMap::new();
    let mut paired: BTreeMap<(String, usize), BTreeMap<&str, bool>> = BTreeMap::new();
    let mut outcomes = String::new();
    for seq in &seqs {
        let run = Run::load(&std::fs::read_to_string(format!("{data}/{seq}.csv")).expect("csv"));
        let path = load_qolo(
            &std::fs::read_to_string(format!("{data}/{seq}_qolo.csv")).expect("qolo csv"),
        );
        let qolo_run = Run {
            people: BTreeMap::from([(-1, path.clone())]),
            end_s: run.end_s,
        };
        let free = free_space(&[&run, &qolo_run]);
        let (map, _) = room(&free);
        let (jobs, in_contact) = crossings(&run, &path);
        println!(
            "{seq}: {:.0} s, space {:.0} x {:.0} m, {} crossings ({in_contact} more start in contact)",
            run.end_s,
            map.dims()[0] as f64 * thor::CELL_M,
            map.dims()[1] as f64 * thor::CELL_M,
            jobs.len()
        );
        let all: Vec<(usize, &str)> = (0..jobs.len())
            .flat_map(|j| methods.iter().map(move |m| (j, *m)))
            .collect();
        let workers = std::thread::available_parallelism().map_or(1, usize::from);
        let mut results: Vec<(usize, &str, Outcome)> = std::thread::scope(|sc| {
            let handles: Vec<_> = (0..workers)
                .map(|w| {
                    let (all, jobs, run, map, free, path) = (&all, &jobs, &run, &map, &free, &path);
                    sc.spawn(move || {
                        all.iter()
                            .skip(w)
                            .step_by(workers)
                            .map(|&(j, m)| {
                                let (_, t0, s, g, ta) = jobs[j];
                                let r = match (m, react) {
                                    ("qolo", _) => as_driven(run, path, t0, ta),
                                    ("nav2", _) => episode_nav2(run, free, react, t0, s, g),
                                    ("tracked", _) => {
                                        episode_tracked(run, map, free, react, t0, s, g)
                                    }
                                    ("anticipate" | "aside", _) => episode_with(
                                        run,
                                        map,
                                        &robot_stack::foresight::ConstantVelocityForecaster {
                                            dt_s: 0.2,
                                            sigma0_m: 0.05,
                                            sigma_growth_mps: 0.15,
                                        },
                                        false,
                                        react,
                                        Some(if m == "aside" {
                                            Anticipate::Search(crowd_reaction())
                                        } else {
                                            Anticipate::LastPlan(crowd_reaction())
                                        }),
                                        t0,
                                        s,
                                        g,
                                        &mut Vec::new(),
                                    ),
                                    (_, Some(r)) => {
                                        episode_reactive(run, map, m == "static", r, t0, s, g)
                                    }
                                    (_, None) => episode(run, map, m == "static", t0, s, g),
                                };
                                (j, m, r)
                            })
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            handles
                .into_iter()
                .flat_map(|h| h.join().expect("worker"))
                .collect()
        });
        results.sort_by_key(|r| (r.0, methods.iter().position(|m| *m == r.1)));
        let mut per: BTreeMap<&str, Tally> = BTreeMap::new();
        for (j, m, (hit, reached, time, clear)) in results {
            let i = jobs[j].0;
            paired.entry((seq.clone(), i)).or_default().insert(m, hit);
            outcomes.push_str(&format!(
                "{{\"run\":\"{seq}\",\"index\":{i},\"method\":\"{m}\",\"collided\":{hit},\"reached\":{reached},\"time_s\":{time:.2},\"min_clear_m\":{clear:.3}}}\n"
            ));
            for tally in [per.entry(m).or_default(), totals.entry(m).or_default()] {
                tally.episodes += 1;
                tally.collided += usize::from(hit);
                tally.reached += usize::from(reached);
                tally.time_s += time;
                tally.min_clearance_m += clear.min(5.0);
            }
        }
        print_table(seq, &per, &methods);
    }
    print_table("all sequences", &totals, &methods);
    if let Some(path) = outcomes_path {
        std::fs::write(path, &outcomes).expect("write outcomes");
    }
    for (a, b) in [
        ("cv", "static"),
        ("cv", "nav2"),
        ("nav2", "static"),
        ("anticipate", "cv"),
        ("anticipate", "nav2"),
        ("aside", "cv"),
        ("aside", "anticipate"),
        ("aside", "nav2"),
        ("tracked", "cv"),
        ("tracked", "static"),
    ]
    .into_iter()
    .filter(|(a, b)| methods.contains(a) && methods.contains(b))
    {
        let (mut only_a, mut only_b) = (0, 0);
        for r in paired.values() {
            match (r.get(a), r.get(b)) {
                (Some(true), Some(false)) => only_a += 1,
                (Some(false), Some(true)) => only_b += 1,
                _ => {}
            }
        }
        println!(
            "== paired (same crossings): only {a} collided {only_a}, only {b} collided {only_b}, exact McNemar p = {:.4}",
            mcnemar_p(only_a, only_b)
        );
    }
}

/// Qolo's own crossings, driven a little later, earlier or to the side:
/// how much of the crowd's room was made for Qolo where and when it was.
fn shifts(data: &str, seqs: &[String]) {
    let loaded: Vec<(Run, Path)> = seqs
        .iter()
        .map(|seq| {
            (
                Run::load(&std::fs::read_to_string(format!("{data}/{seq}.csv")).expect("csv")),
                load_qolo(
                    &std::fs::read_to_string(format!("{data}/{seq}_qolo.csv")).expect("qolo csv"),
                ),
            )
        })
        .collect();
    let r = crowd_reaction();
    println!("Qolo's path, shifted: collisions over every crossing, people as recorded | reacting as fitted (--fit)");
    println!(
        "  {:>7} {:>11} {:>11} | {:>11} {:>11}",
        "lag", "on its path", "0.5 m left", "on its path", "0.5 m left"
    );
    for lag in [-4.0, -2.0, -1.0, 0.0, 1.0, 2.0, 4.0] {
        let mut n = 0;
        let mut hits = [0usize; 4];
        for (run, path) in &loaded {
            for (_, t0, _, _, ta) in crossings(run, path).0 {
                n += 1;
                for (k, (side, reaction)) in
                    [(0.0, None), (0.5, None), (0.0, Some(&r)), (0.5, Some(&r))]
                        .into_iter()
                        .enumerate()
                {
                    let c = ghost(run, path, (t0, ta), (lag, side), reaction, 1);
                    hits[k] += usize::from(c.iter().any(|c| *c <= 0.0));
                }
            }
        }
        let pct = |k: usize| 100.0 * k as f64 / n.max(1) as f64;
        println!(
            "  {lag:>+6.0}s {:>10.0}% {:>10.0}% | {:>10.0}% {:>10.0}%",
            pct(hits[0]),
            pct(hits[1]),
            pct(hits[2]),
            pct(hits[3])
        );
    }
}

/// How people in CrowdBot's markets make room for a robot, as `--fit`
/// found it: THÖR's social force four times as strong, sidesteps up to
/// 2 m.
fn crowd_reaction() -> Reaction {
    Reaction {
        strength_mps2: 8.0,
        max_offset_m: 2.0,
        ..Reaction::default()
    }
}

/// Clearance (m) to the nearest person every `every` steps of 0.05 s of a robot driving
/// Qolo's crossing `lag_s` later and `side_m` to its left, with people
/// reacting to it by `reaction` (or as recorded).
fn ghost(
    run: &Run,
    path: &[(f64, DVec3)],
    (t0, ta): (f64, f64),
    (lag_s, side_m): (f64, f64),
    reaction: Option<&Reaction>,
    every: usize,
) -> Vec<f64> {
    const SUB: usize = 8;
    let dt = FRAME_DT_S / SUB as f64;
    let mut offsets = thor::Offsets::default();
    let mut out = Vec::new();
    let mut k = 0;
    let mut t = t0;
    while t <= ta + 1e-9 {
        let at = t - lag_s;
        let heading = (qolo_at(path, at + 0.4) - qolo_at(path, at - 0.4)).normalize_or_zero();
        let q = qolo_at(path, at) + DVec3::new(-heading.y, heading.x, 0.0) * side_m;
        let people = match reaction {
            Some(r) => offsets.step(run, r, q, t, dt),
            None => run.present(t),
        };
        if k % every == 0 {
            if let Some(c) = people
                .iter()
                .map(|p| q.distance(*p) - ROBOT_RADIUS_M - PED_RADIUS_M)
                .min_by(f64::total_cmp)
            {
                out.push(c);
            }
        }
        k += 1;
        t = t0 + k as f64 * dt;
    }
    out
}

/// Where people would have walked without Qolo: each track less the
/// sidestep `reaction` would have made for Qolo along the way (the same
/// social force and spring as `Offsets::step`, pushed from where the person
/// was recorded). Replaying these with the same reaction to Qolo gives the
/// recording back; with it to another robot, people no longer make room
/// for a Qolo that is not there.
fn unreact(run: &Run, path: &[(f64, DVec3)], r: &Reaction) -> Run {
    const SUB: usize = 8;
    let dt = FRAME_DT_S / SUB as f64;
    let people = run
        .people
        .iter()
        .map(|(id, track)| {
            let (mut off, mut vel) = (DVec3::ZERO, DVec3::ZERO);
            let mut out = Vec::with_capacity(track.len());
            for (i, &(ti, pi)) in track.iter().enumerate() {
                if i > 0 {
                    let tp = track[i - 1].0;
                    if ti - tp > 1.5 * FRAME_DT_S {
                        (off, vel) = (DVec3::ZERO, DVec3::ZERO);
                    } else {
                        let n_sub = (((ti - tp) / dt).round() as usize).max(1);
                        for k in 1..=n_sub {
                            let t = tp + (ti - tp) * k as f64 / n_sub as f64;
                            let rec = Run::position(track, t).unwrap_or(pi);
                            let q = qolo_at(path, t);
                            let away = (rec - q).truncate();
                            let d = away.length().max(1e-6);
                            let n = (away / d).extend(0.0);
                            let walking = Run::position(track, t - FRAME_DT_S)
                                .map_or(glam::DVec2::ZERO, |b| (rec - b).truncate())
                                .normalize_or_zero();
                            let cos = if walking == glam::DVec2::ZERO {
                                1.0
                            } else {
                                walking.dot(-away / d)
                            };
                            let w = r.behind + (1.0 - r.behind) * 0.5 * (1.0 + cos);
                            let push = r.strength_mps2
                                * ((ROBOT_RADIUS_M + PED_RADIUS_M - d) / r.range_m).exp()
                                * w;
                            let acc = n * push - off * r.spring - vel * 2.0 * r.spring.sqrt();
                            let h = (ti - tp) / n_sub as f64;
                            vel = (vel + acc * h).clamp_length_max(r.max_speed_mps);
                            off = (off + vel * h).clamp_length_max(r.max_offset_m);
                        }
                    }
                }
                out.push((ti, pi - off));
            }
            (*id, out)
        })
        .collect();
    Run {
        people,
        end_s: run.end_s,
    }
}

fn quantiles(mut v: Vec<f64>) -> [f64; 4] {
    v.sort_by(f64::total_cmp);
    let q = |p: f64| {
        v.get(((v.len() as f64 - 1.0) * p).round() as usize)
            .copied()
            .unwrap_or(0.0)
    };
    [q(0.05), q(0.1), q(0.25), q(0.5)]
}

/// Learn how people make room for a robot: the reaction under which a
/// robot driving Qolo's path 2 s off or 0.5 m to the side gets the room
/// the real crowd gave Qolo (clearance to the nearest person, 5th, 10th,
/// 25th and 50th percentile over time); then check it on other shifts.
#[allow(clippy::too_many_lines)]
fn fit(data: &str, seqs: &[String]) {
    let loaded: Vec<(Run, Path, Vec<Crossing>)> = seqs
        .iter()
        .map(|seq| {
            let run =
                Run::load(&std::fs::read_to_string(format!("{data}/{seq}.csv")).expect("csv"));
            let path = load_qolo(
                &std::fs::read_to_string(format!("{data}/{seq}_qolo.csv")).expect("qolo csv"),
            );
            let c = crossings(&run, &path).0;
            (run, path, c)
        })
        .collect();
    let clean_runs = |r: Option<&Reaction>, clean: bool| -> Vec<Option<Run>> {
        loaded
            .iter()
            .map(|(run, path, _)| r.filter(|_| clean).map(|r| unreact(run, path, r)))
            .collect()
    };
    let clearances_in = |shift: (f64, f64), r: Option<&Reaction>, cleaned: &[Option<Run>]| {
        let mut all = Vec::new();
        for ((run, path, cs), c) in loaded.iter().zip(cleaned) {
            for &(_, t0, _, _, ta) in cs {
                all.extend(ghost(
                    c.as_ref().unwrap_or(run),
                    path,
                    (t0, ta),
                    shift,
                    r,
                    8,
                ));
            }
        }
        all
    };
    let clearances =
        |shift: (f64, f64), r: Option<&Reaction>| clearances_in(shift, r, &clean_runs(None, false));
    let real = quantiles(clearances((0.0, 0.0), None));
    let rate =
        |v: &[f64]| 100.0 * v.iter().filter(|c| **c <= 0.0).count() as f64 / v.len().max(1) as f64;
    println!(
        "Qolo as driven: clearance 5/10/25/50th percentile {:.2} / {:.2} / {:.2} / {:.2} m",
        real[0], real[1], real[2], real[3]
    );
    let train = [(-2.0, 0.0), (2.0, 0.0), (0.0, 0.5), (0.0, -0.5)];
    let test = [
        (-4.0, 0.0),
        (4.0, 0.0),
        (-1.0, 0.0),
        (1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
    ];
    let mut grid = Vec::new();
    for strength_mps2 in [2.0, 4.0, 8.0, 16.0] {
        for range_m in [0.3, 0.6] {
            for anticipation_s in [0.0, 1.0, 2.0, 3.0] {
                grid.push(Reaction {
                    strength_mps2,
                    range_m,
                    anticipation_s,
                    max_offset_m: 2.0,
                    ..Reaction::default()
                });
            }
        }
    }
    let score = |r: &Reaction, shifts: &[(f64, f64)], clean: bool| {
        let cleaned = clean_runs(Some(r), clean);
        let mut err = 0.0;
        let mut v = Vec::new();
        for s in shifts {
            let c = clearances_in(*s, Some(r), &cleaned);
            let q = quantiles(c.clone());
            err += q
                .iter()
                .zip(real)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>();
            v.extend(c);
        }
        (err / shifts.len() as f64, rate(&v))
    };
    let workers = std::thread::available_parallelism().map_or(1, usize::from);
    let none = Reaction {
        strength_mps2: 0.0,
        ..Reaction::default()
    };
    for clean in [false, true] {
        let mut scored: Vec<(usize, (f64, f64))> = std::thread::scope(|sc| {
            let hs: Vec<_> = (0..workers)
                .map(|w| {
                    let (grid, score) = (&grid, &score);
                    sc.spawn(move || {
                        (w..grid.len())
                            .step_by(workers)
                            .map(|i| (i, score(&grid[i], &train, clean)))
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            hs.into_iter()
                .flat_map(|h| h.join().expect("worker"))
                .collect()
        });
        scored.sort_by(|a, b| a.1 .0.total_cmp(&b.1 .0));
        println!(
            "{}: fit on lag -2 / +2 s and 0.5 m to either side (squared error of the percentiles, contact rate over time):",
            if clean {
                "people as they would have walked without Qolo (unreact), reacting"
            } else {
                "people as recorded, reacting"
            }
        );
        for (i, (e, c)) in scored.iter().take(5) {
            println!(
                "  {:?}: error {e:.4}, in contact {c:.1} % of the time",
                grid[*i]
            );
        }
        let best = grid[scored[0].0];
        println!("  check on lag -4 / +4 / -1 / +1 s and 1 m to either side:");
        let mut check = vec![
            ("THÖR's default", Reaction::default()),
            ("best fit", best),
            ("crowd_reaction", crowd_reaction()),
        ];
        if !clean {
            check.insert(0, ("as recorded", none));
        }
        for (name, r) in check {
            let (e, c) = score(&r, &test, clean);
            println!("    {name:15} error {e:.4}, in contact {c:.1} % of the time");
        }
    }
    println!(
        "(Qolo as driven: in contact {:.1} % of the time)",
        rate(&clearances((0.0, 0.0), None))
    );
}

/// Exact two-sided sign test on discordant pairs (McNemar).
fn mcnemar_p(b: usize, c: usize) -> f64 {
    let n = b + c;
    if n == 0 {
        return 1.0;
    }
    let mut pmf = 0.5f64.powi(n as i32);
    let mut tail = 0.0;
    for k in 0..=b.min(c) {
        if k > 0 {
            pmf *= (n - k + 1) as f64 / k as f64;
        }
        tail += pmf;
    }
    (2.0 * tail).min(1.0)
}

/// Wilson 95 % interval for `k` successes in `n`.
fn wilson(k: usize, n: usize) -> (f64, f64) {
    if n == 0 {
        return (0.0, 1.0);
    }
    let (z, n, p) = (1.96f64, n as f64, k as f64 / n as f64);
    let centre = (p + z * z / (2.0 * n)) / (1.0 + z * z / n);
    let half = z / (1.0 + z * z / n) * (p * (1.0 - p) / n + z * z / (4.0 * n * n)).sqrt();
    ((centre - half).max(0.0), (centre + half).min(1.0))
}

fn print_table(name: &str, t: &BTreeMap<&str, Tally>, methods: &[&str]) {
    println!("== {name}");
    println!(
        "  {:9} {:>8} {:>10} {:>15} {:>9} {:>10} {:>14}",
        "model", "episodes", "collisions", "95% CI", "reached", "mean time", "mean min clear"
    );
    for m in methods {
        let x = t.get(m).copied().unwrap_or_default();
        let n = x.episodes.max(1) as f64;
        let (lo, hi) = wilson(x.collided, x.episodes);
        println!(
            "  {m:9} {:>8} {:>9.1}% {:>6.1}-{:<6.1}% {:>8.0}% {:>9.1}s {:>13.2}m",
            x.episodes,
            100.0 * x.collided as f64 / n,
            100.0 * lo,
            100.0 * hi,
            100.0 * x.reached as f64 / n,
            x.time_s / n,
            x.min_clearance_m / n
        );
    }
}

/// The forecast planner on what the robot's own laser tracks among these
/// people (`support/sense.rs`, as `thor_crossing --tracked`).
#[cfg(feature = "perception")]
fn episode_tracked(
    run: &Run,
    map: &std::sync::Arc<robot_stack::navigation::VoxelGrid>,
    free: &std::collections::HashSet<(i64, i64)>,
    react: Option<Reaction>,
    t0: f64,
    start: DVec3,
    goal: DVec3,
) -> Outcome {
    sense::episode_sensed(run, map, free, react, t0, start, goal, &mut Vec::new())
}

#[cfg(not(feature = "perception"))]
fn episode_tracked(
    _: &Run,
    _: &std::sync::Arc<robot_stack::navigation::VoxelGrid>,
    _: &std::collections::HashSet<(i64, i64)>,
    _: Option<Reaction>,
    _: f64,
    _: DVec3,
    _: DVec3,
) -> Outcome {
    panic!("--tracked needs --features navigation,perception");
}
