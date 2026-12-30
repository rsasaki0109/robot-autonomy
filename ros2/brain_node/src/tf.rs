//! The transforms on `/tf` and `/tf_static`, as tf2's buffer keeps them:
//! the last 10 s, interpolated.

use crate::Pose;
use std::collections::{HashMap, VecDeque};

const KEEP_NS: i64 = 10_000_000_000;

/// A rigid transform: turn by the quaternion `q` (x, y, z, w), then move by `t`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    pub t: [f64; 3],
    pub q: [f64; 4],
}

impl Transform {
    pub const IDENTITY: Self = Self {
        t: [0.0; 3],
        q: [0.0, 0.0, 0.0, 1.0],
    };

    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let r = rotate(self.q, p);
        [r[0] + self.t[0], r[1] + self.t[1], r[2] + self.t[2]]
    }

    /// `self` after `other`.
    pub fn after(&self, other: &Self) -> Self {
        Self {
            t: self.apply(other.t),
            q: times(self.q, other.q),
        }
    }

    pub fn inverse(&self) -> Self {
        let q = [-self.q[0], -self.q[1], -self.q[2], self.q[3]];
        let t = rotate(q, self.t);
        Self {
            t: [-t[0], -t[1], -t[2]],
            q,
        }
    }

    /// Seen from above.
    pub fn flat(&self) -> Pose {
        [self.t[0], self.t[1], yaw_of(self.q)]
    }

    /// Its roll and pitch alone.
    pub fn leaning(&self) -> Self {
        let (z, w) = (-0.5 * yaw_of(self.q)).sin_cos();
        Self {
            t: [0.0; 3],
            q: times([0.0, 0.0, z, w], self.q),
        }
    }

    fn between(&self, to: &Self, u: f64) -> Self {
        let t = std::array::from_fn(|i| self.t[i] + u * (to.t[i] - self.t[i]));
        let dot: f64 = (0..4).map(|i| self.q[i] * to.q[i]).sum();
        let (dot, sign) = if dot < 0.0 { (-dot, -1.0) } else { (dot, 1.0) };
        let (a, b) = if dot > 0.9999995 {
            (1.0 - u, u)
        } else {
            let th = dot.acos();
            (((1.0 - u) * th).sin() / th.sin(), (u * th).sin() / th.sin())
        };
        let q: [f64; 4] = std::array::from_fn(|i| a * self.q[i] + b * sign * to.q[i]);
        Self { t, q: unit(q) }
    }
}

pub fn yaw_of([x, y, z, w]: [f64; 4]) -> f64 {
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

pub(crate) fn unit(q: [f64; 4]) -> [f64; 4] {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if n < 1e-12 {
        return Transform::IDENTITY.q;
    }
    q.map(|v| v / n)
}

pub(crate) fn times(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let ([ax, ay, az, aw], [bx, by, bz, bw]) = (a, b);
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

pub(crate) fn rotate(q: [f64; 4], p: [f64; 3]) -> [f64; 3] {
    let r = times(
        times(q, [p[0], p[1], p[2], 0.0]),
        [-q[0], -q[1], -q[2], q[3]],
    );
    [r[0], r[1], r[2]]
}

/// A frame's place in its parent, over time.
struct Link {
    parent: String,
    fixed: bool,
    /// (time in ns, the transform), oldest first.
    seen: VecDeque<(i64, Transform)>,
}

impl Link {
    /// At `at` (ns), between the two around it; None outside what was seen.
    fn at(&self, at: i64) -> Option<Transform> {
        if self.fixed {
            return self.seen.back().map(|s| s.1);
        }
        let k = self.seen.partition_point(|s| s.0 < at);
        let after = self.seen.get(k)?;
        if after.0 == at {
            return Some(after.1);
        }
        let before = self.seen.get(k.checked_sub(1)?)?;
        let u = (at - before.0) as f64 / (after.0 - before.0) as f64;
        Some(before.1.between(&after.1, u))
    }
}

#[derive(Default)]
pub struct Buffer {
    links: HashMap<String, Link>,
}

impl Buffer {
    /// `child`'s place in `parent` at `at` (ns).
    pub fn insert(&mut self, parent: &str, child: &str, at: i64, tf: Transform, fixed: bool) {
        let (parent, child) = (plain(parent), plain(child));
        let tf = Transform {
            q: unit(tf.q),
            ..tf
        };
        let link = self.links.entry(child.to_owned()).or_insert_with(|| Link {
            parent: parent.to_owned(),
            fixed,
            seen: VecDeque::new(),
        });
        if link.parent != parent {
            parent.clone_into(&mut link.parent);
            link.seen.clear();
        }
        link.fixed = fixed;
        if fixed {
            link.seen.clear();
            link.seen.push_back((at, tf));
            return;
        }
        let newest = link.seen.back().map_or(i64::MIN, |s| s.0);
        if at > newest {
            link.seen.push_back((at, tf));
            while link.seen.front().is_some_and(|s| s.0 < at - KEEP_NS) {
                link.seen.pop_front();
            }
        } else if at >= newest - KEEP_NS {
            let k = link.seen.partition_point(|s| s.0 < at);
            if link.seen[k].0 != at {
                link.seen.insert(k, (at, tf));
            }
        }
    }

    /// Forget what moves, as when the clock goes back.
    pub fn clear(&mut self) {
        self.links.retain(|_, l| l.fixed);
    }

    /// The frames from `frame` up to its root.
    fn up<'a>(&'a self, frame: &'a str) -> Vec<&'a str> {
        let mut chain = vec![frame];
        while let Some(l) = self.links.get(chain[chain.len() - 1]) {
            if chain.len() > 100 {
                break;
            }
            chain.push(&l.parent);
        }
        chain
    }

    /// What takes `source`'s coordinates to `target`'s, at `at` (ns) or, with
    /// None, at the latest time every link between them is known; and that
    /// time (0 when nothing between them moves).
    pub fn lookup(&self, target: &str, source: &str, at: Option<i64>) -> Option<(Transform, i64)> {
        let (target, source) = (plain(target), plain(source));
        let (mut down, mut up) = (self.up(target), self.up(source));
        let meet = *up.iter().find(|f| down.contains(f))?;
        down.truncate(down.iter().position(|f| *f == meet)?);
        up.truncate(up.iter().position(|f| *f == meet)?);
        let at = match at {
            Some(at) => at,
            None => {
                let moving = down.iter().chain(&up).map(|f| &self.links[*f]);
                let latest = moving
                    .filter(|l| !l.fixed)
                    .map(|l| l.seen.back().map_or(i64::MIN, |s| s.0));
                latest.min().unwrap_or(0)
            }
        };
        let climb = |frames: &[&str]| {
            frames.iter().try_fold(Transform::IDENTITY, |tf, f| {
                Some(self.links[*f].at(at)?.after(&tf))
            })
        };
        Some((climb(&down)?.inverse().after(&climb(&up)?), at))
    }
}

fn plain(frame: &str) -> &str {
    frame.strip_prefix('/').unwrap_or(frame)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turned(x: f64, y: f64, yaw: f64) -> Transform {
        Transform {
            t: [x, y, 0.0],
            q: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
        }
    }

    fn buffer() -> Buffer {
        let mut b = Buffer::default();
        b.insert("map", "odom", 0, turned(1.0, 0.0, 0.0), false);
        b.insert("map", "odom", 100, turned(1.0, 2.0, 0.0), false);
        b.insert("odom", "base", 0, turned(0.0, 0.0, 0.0), false);
        b.insert("odom", "base", 80, turned(4.0, 0.0, 1.6), false);
        b.insert("base", "laser", 0, turned(-0.1, 0.0, 0.0), true);
        b
    }

    #[test]
    fn leans_as_it_stands() {
        // Turned by 2 rad, nose down by 0.3: what is ahead is lower.
        let pitch = [0.0, 0.15f64.sin(), 0.0, 0.15f64.cos()];
        let on = Transform {
            t: [3.0, 4.0, 1.0],
            q: times(turned(0.0, 0.0, 2.0).q, pitch),
        };
        let p = on.leaning().apply([1.0, 2.0, 0.0]);
        let want = [0.3f64.cos(), 2.0, -0.3f64.sin()];
        assert!(p.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9));
    }

    #[test]
    fn interpolates_each_link() {
        let p = buffer().lookup("map", "base", Some(40)).unwrap().0.flat();
        assert!(
            (p[0] - 3.0).abs() < 1e-9 && (p[1] - 0.8).abs() < 1e-9 && (p[2] - 0.8).abs() < 1e-9
        );
    }

    #[test]
    fn latest_is_what_all_links_have() {
        assert_eq!(buffer().lookup("map", "laser", None).unwrap().1, 80);
        assert_eq!(buffer().lookup("base", "laser", None).unwrap().1, 0);
    }

    #[test]
    fn never_past_what_was_seen() {
        assert!(buffer().lookup("map", "base", Some(90)).is_none());
        assert!(buffer().lookup("map", "base", Some(-1)).is_none());
        assert!(buffer().lookup("map", "elsewhere", None).is_none());
    }

    #[test]
    fn the_way_back_undoes_the_way_there() {
        let b = buffer();
        let there = b.lookup("map", "laser", Some(50)).unwrap().0;
        let back = b.lookup("laser", "map", Some(50)).unwrap().0;
        let p = back.apply(there.apply([1.0, 2.0, 3.0]));
        assert!((p[0] - 1.0).abs() + (p[1] - 2.0).abs() + (p[2] - 3.0).abs() < 1e-9);
    }

    #[test]
    fn keeps_ten_seconds() {
        let mut b = Buffer::default();
        for k in 0..200 {
            b.insert("a", "b", k * 100_000_000, Transform::IDENTITY, false);
        }
        assert!(b.lookup("a", "b", Some(9_000_000_000)).is_none());
        assert!(b.lookup("a", "b", Some(10_000_000_000)).is_some());
    }
}
