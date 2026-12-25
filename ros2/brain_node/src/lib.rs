//! What the node works out without ROS: where frames are to one another
//! ([`tf`]), where the robot has gone ([`odometry`]), the velocity that
//! follows a plan ([`follow`], [`foresee`]) and the pose at which a scan fits the map
//! ([`relocalise`], [`localise`]); and maps from their files ([`map_file`]).

pub mod follow;
pub mod foresee;
pub mod localise;
pub mod locate;
pub mod map_file;
pub mod odometry;
pub mod pace;
pub mod relocalise;
pub mod tf;

/// A pose on the ground: x (m), y (m), heading (rad).
pub type Pose = [f64; 3];

/// An angle brought into [-pi, pi).
pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// The transform `a` then `b`: `a` applied to `b`.
pub fn compose(a: Pose, b: Pose) -> Pose {
    let (s, c) = a[2].sin_cos();
    [
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        wrap(a[2] + b[2]),
    ]
}

pub fn inverse(a: Pose) -> Pose {
    let (s, c) = a[2].sin_cos();
    [-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]]
}

/// `pose` moved on as the robot moved from `then` to `now` (both in another
/// frame, as the odometry sees it).
pub fn carried(pose: Pose, then: Pose, now: Pose) -> Pose {
    compose(pose, compose(inverse(then), now))
}
