//! Where people walk, learnt from the tracks, as a cost for the planner to
//! be there (`nav_brain --flow-cost W`): so that the robot neither waits
//! nor goes along where people pass when it can help it.
//!
//! Each frame, every track walking (over [`WALKING_MPS`]) adds the frame's
//! time to the cells within [`REACH_M`] of it; that presence fades with
//! [`FORGET_S`]. A cell's cost per second is `W (1 - exp(-presence /
//! SATURATE_S))`: the more people have passed, the nearer `W`.

use glam::DVec3;
use robot_navigation::{CostField, VoxelGrid};

/// Slower tracks are standing (or things the map lacks), not walking.
const WALKING_MPS: f64 = 0.3;
/// A walking person's room: their radius and a margin.
const REACH_M: f64 = 0.35;
/// How long people's passing is remembered (s, a time constant).
const FORGET_S: f64 = 120.0;
/// Presence (s) at which a cell's cost is two thirds of the weight.
const SATURATE_S: f64 = 2.0;
const CELL_M: f64 = 0.2;
/// Presence (s) from which a cell is where people walk (`walked`).
const WALKED_S: f64 = 0.3;

pub(crate) struct Flow {
    weight: f64,
    /// Learn where people walk even with no cost for it (for `walked`).
    learn: bool,
    presence: Vec<f32>,
    field: Option<CostField>,
    last_t: Option<f64>,
}

impl Flow {
    /// `weight`: the cost; `learn`: learn where people walk all the same.
    pub(crate) fn new(weight: f64, learn: bool) -> Self {
        Self {
            weight,
            learn,
            presence: Vec::new(),
            field: None,
            last_t: None,
        }
    }

    /// Adds this frame's walking tracks (`[x, y, vx, vy]`) at `t` (s); the
    /// grid covers `map` (made at the first frame).
    pub(crate) fn observe(&mut self, map: &VoxelGrid, tracks: &[[f64; 4]], t: f64) {
        if self.weight <= 0.0 && !self.learn {
            return;
        }
        let field = self.field.get_or_insert_with(|| {
            let (o, d, r) = (map.origin_m(), map.dims(), map.resolution_m());
            let w = (d[0] as f64 * r / CELL_M).ceil() as usize;
            let h = (d[1] as f64 * r / CELL_M).ceil() as usize;
            CostField::zeros([o.x, o.y], CELL_M, w, h)
        });
        if self.presence.len() != field.cost_per_s.len() {
            self.presence = vec![0.0; field.cost_per_s.len()];
        }
        let dt = self.last_t.map_or(0.0, |l| (t - l).clamp(0.0, 1.0));
        self.last_t = Some(t);
        let fade = (-dt / FORGET_S).exp() as f32;
        for p in &mut self.presence {
            *p *= fade;
        }
        let k = (REACH_M / CELL_M).ceil() as i64;
        for &[x, y, vx, vy] in tracks {
            if vx.hypot(vy) < WALKING_MPS {
                continue;
            }
            let Some(c) = field.cell_of(DVec3::new(x, y, 0.0)) else {
                continue;
            };
            let (cu, cv) = ((c % field.width) as i64, (c / field.width) as i64);
            for v in (cv - k).max(0)..=(cv + k).min(field.height as i64 - 1) {
                for u in (cu - k).max(0)..=(cu + k).min(field.width as i64 - 1) {
                    let cx = field.origin_m[0] + (u as f64 + 0.5) * CELL_M;
                    let cy = field.origin_m[1] + (v as f64 + 0.5) * CELL_M;
                    if (cx - x).hypot(cy - y) <= REACH_M {
                        self.presence[v as usize * field.width + u as usize] += dt as f32;
                    }
                }
            }
        }
        for (c, p) in field.cost_per_s.iter_mut().zip(&self.presence) {
            *c = (self.weight * (1.0 - (-f64::from(*p) / SATURATE_S).exp())) as f32;
        }
    }

    /// Whether people have been seen walking at `p` (for over
    /// [`WALKED_S`] of the time remembered).
    pub(crate) fn walked(&self, p: DVec3) -> bool {
        self.field
            .as_ref()
            .and_then(|f| f.cell_of(p))
            .is_some_and(|c| f64::from(self.presence[c]) >= WALKED_S)
    }

    /// The cost field, once there is one (none with weight 0).
    pub(crate) fn field(&self) -> Option<&CostField> {
        self.field.as_ref().filter(|_| self.weight > 0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walking_people_make_their_way_cost_and_standing_ones_do_not() {
        let map = VoxelGrid::new(DVec3::new(-2.0, -2.0, 0.0), 0.1, [40, 40, 1]).unwrap();
        let mut flow = Flow::new(1.0, false);
        for k in 0..=100 {
            let t = f64::from(k) * 0.1;
            // One walking along y = 0, one standing at (1, 1).
            let x = -1.5 + 0.3 * t;
            flow.observe(&map, &[[x, 0.0, 0.3 + 1e-6, 0.0], [1.0, 1.0, 0.0, 0.0]], t);
        }
        let f = flow.field().unwrap();
        let on = f.at(DVec3::new(0.0, 0.0, 0.0));
        assert!(on > 0.3, "on the way: {on}");
        assert!(f.at(DVec3::new(0.0, 0.8, 0.0)) < 1e-6);
        assert!(f.at(DVec3::new(1.0, 1.0, 0.0)) < 1e-6);
        assert!(flow.walked(DVec3::new(0.0, 0.0, 0.0)));
        assert!(!flow.walked(DVec3::new(1.0, 1.0, 0.0)));
        assert!(Flow::new(0.0, true).field().is_none());
    }
}
