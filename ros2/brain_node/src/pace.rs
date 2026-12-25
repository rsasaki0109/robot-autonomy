//! How fast the robot really goes, learnt as it drives: told to go at a
//! speed for a while and going steadily slower, that is its fastest.

/// The command held this long (s), and the wheels steady over the last part.
const HELD_S: f64 = 1.5;
const STEADY_S: f64 = 0.7;
/// Held: within this share; steady: likewise; slower: below this share.
const SAME: f64 = 0.02;
const STEADY: f64 = 0.05;
const SLOWER: f64 = 0.9;
/// Slower than this (m/s, rad/s) it is stuck, not slow.
const STUCK: f64 = 0.05;

/// One of the ways it moves: ahead, or turning.
#[derive(Default)]
pub struct Pace {
    told: f64,
    since: Option<f64>,
    /// The speeds since the wheels may have settled, the least and the most.
    seen: Option<(f64, f64)>,
}

impl Pace {
    /// Told to go at `told` at `t`, it goes at `goes`: its fastest, once found
    /// to be less than told.
    pub fn saw(&mut self, t: f64, told: f64, goes: f64) -> Option<f64> {
        let same = (told - self.told).abs() <= SAME * told.abs();
        let since = self.since.filter(|s| same && told != 0.0 && t >= *s);
        let Some(since) = since else {
            *self = Self {
                told,
                since: Some(t),
                seen: None,
            };
            return None;
        };
        if t - since < HELD_S - STEADY_S {
            return None;
        }
        let goes = goes * told.signum();
        let (low, high) = self
            .seen
            .map_or((goes, goes), |(l, h)| (l.min(goes), h.max(goes)));
        self.seen = Some((low, high));
        if t - since < HELD_S {
            return None;
        }
        let steady = high - low <= STEADY * high;
        self.since = Some(t); // look again
        self.seen = None;
        (steady && low > STUCK && high < SLOWER * told.abs()).then_some(high)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Told `told`, a robot that speeds up at `accel` to at most `top`.
    fn drive(told: f64, top: f64, accel: f64) -> Option<f64> {
        let (mut pace, mut v) = (Pace::default(), 0.0);
        (0..100).find_map(|k| {
            v = (v + accel * 0.05_f64).min(top).min(told.abs());
            pace.saw(f64::from(k) * 0.05, told, v * told.signum())
        })
    }

    #[test]
    fn a_slow_robots_fastest_is_found() {
        let found = drive(0.5, 0.22, 1.0).unwrap();
        assert!((found - 0.22).abs() < 1e-9);
        assert!((drive(-0.5, 0.22, 1.0).unwrap() - 0.22).abs() < 1e-9);
    }

    #[test]
    fn doing_as_told_speeding_up_or_stuck_is_not_slow() {
        assert_eq!(drive(0.5, 1.0, 1.0), None);
        assert_eq!(drive(0.5, 0.47, 1.0), None);
        assert_eq!(drive(0.5, 1.0, 0.1), None);
        assert_eq!(drive(0.5, 0.0, 1.0), None);
    }

    #[test]
    fn a_command_that_changes_says_nothing() {
        let mut pace = Pace::default();
        let found = (0..200).find_map(|k| {
            let told = 0.3 + 0.1 * f64::from(k % 20 / 10);
            pace.saw(f64::from(k) * 0.05, told, 0.2)
        });
        assert_eq!(found, None);
    }
}
