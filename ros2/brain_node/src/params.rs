//! The node's parameters: those of `scripts/ros2/brain_node.py`, whose
//! docstring says what each does.

use brain_node::follow::{padded, Follow};
use r2r::{Parameter, ParameterValue};

pub struct Params {
    pub brain: String,
    pub brain_args: Vec<String>,
    pub replan_s: f64,
    pub follow: Follow,
    /// Choose commands by playing them forward ([`brain_node::foresee`]).
    pub foresee: bool,
    /// How fast the robot speeds up (m/s²) and starts to turn (rad/s²).
    pub accel: f64,
    pub turn_accel: f64,
    /// `--radius`.
    pub radius: f64,
    pub map_frame: String,
    /// The map's YAML, read here; None: it comes on `/map`.
    pub map: Option<String>,
    pub base_frame: String,
    pub odom_frame: String,
    /// The gyro's topic: the node then gives TF `odom_frame` -> `base_frame`
    /// from the wheels' speed and the gyro's turn rate. None: something else does.
    pub imu_topic: Option<String>,
    /// The point cloud's topic, with `points`; else the laser's scans.
    pub cloud: Option<String>,
    pub cloud_z: (f64, f64),
    pub cloud_cell: f64,
    pub use_goal_yaw: bool,
    pub through_tolerance: f64,
    pub failure_tolerance: f64,
    pub cmd_vel_topic: String,
    pub stamped_cmd_vel: bool,
    pub autostart: bool,
    pub filter_info_topics: Vec<String>,
    /// Keep the robot on the map from every scan, in AMCL's place.
    pub localise: bool,
    /// With `localise`, find the place too when `/initialpose` does not say it.
    pub locate: bool,
    /// How far off returns are fitted (m).
    pub localise_range: f64,
    pub relocalise: bool,
    pub scan_match: bool,
    pub slip_check: bool,
    pub verify_goal: bool,
    pub footprint: Option<Vec<[f64; 2]>>,
    pub footprint_padding: f64,
    pub localisation_padding: f64,
    pub max_localisation_padding: f64,
    pub outline_guard: bool,
    pub outline_margin: f64,
    pub outline_horizon_s: f64,
    pub use_sim_time: bool,
    /// The robot as 16 points round `--radius`, to publish without a footprint.
    pub round: Vec<[f64; 2]>,
}

/// A parameter's type: how to read an override of it.
trait Kind: Sized {
    fn read(v: &ParameterValue) -> Option<Self>;
    fn value(&self) -> ParameterValue;
}

impl Kind for bool {
    fn read(v: &ParameterValue) -> Option<Self> {
        match v {
            ParameterValue::Bool(b) => Some(*b),
            _ => None,
        }
    }
    fn value(&self) -> ParameterValue {
        ParameterValue::Bool(*self)
    }
}

impl Kind for f64 {
    fn read(v: &ParameterValue) -> Option<Self> {
        match v {
            ParameterValue::Double(d) => Some(*d),
            ParameterValue::Integer(i) => Some(*i as f64),
            _ => None,
        }
    }
    fn value(&self) -> ParameterValue {
        ParameterValue::Double(*self)
    }
}

impl Kind for String {
    fn read(v: &ParameterValue) -> Option<Self> {
        match v {
            ParameterValue::String(s) => Some(s.clone()),
            ParameterValue::NotSet => Some(Self::new()),
            _ => None,
        }
    }
    fn value(&self) -> ParameterValue {
        ParameterValue::String(self.clone())
    }
}

/// The parameter `name`: its override, else `default`, which is declared
/// (so that `ros2 param` sees it).
fn get<T: Kind>(node: &r2r::Node, name: &str, default: T) -> Result<T, String> {
    let mut params = node.params.lock().unwrap();
    let given = params.get(name).map(|p| p.value.clone());
    let value = match given {
        Some(v) => {
            T::read(&v).ok_or_else(|| format!("parameter {name}: {v:?} is not of its type"))?
        }
        None => default,
    };
    params.insert(name.to_owned(), Parameter::new(value.value()));
    Ok(value)
}

/// A footprint, "[[x, y], ...]", as Nav2's costmaps have it.
fn outline(text: &str) -> Result<Vec<[f64; 2]>, String> {
    serde_json::from_str(text).map_err(|e| format!("parameter footprint: {e}"))
}

impl Params {
    pub fn read(node: &r2r::Node) -> Result<Self, String> {
        let text = |name: &str, default: &str| get(node, name, default.to_owned());
        let number = |name: &str, default: f64| get(node, name, default);
        let flag = |name: &str, default: bool| get(node, name, default);
        let brain_args = words(&text("brain_args", "")?);
        let radius = brain_args.iter().position(|a| a == "--radius");
        let radius = radius
            .and_then(|k| brain_args.get(k + 1)?.parse().ok())
            .unwrap_or(0.35);
        let (cloud, points) = (text("cloud", "utlidar/cloud")?, flag("points", false)?);
        let filters = text("filter_info_topics", "")?;
        let footprint = text("footprint", "")?;
        let padding = number("footprint_padding", 0.01)?;
        let footprint = match footprint.trim() {
            "" => None,
            given => Some(padded(&outline(given)?, padding)),
        };
        Ok(Self {
            brain: text("brain", "target/release/examples/nav_brain")?,
            brain_args,
            replan_s: number("replan_s", 0.4)?,
            follow: Follow {
                kp: number("kp", 1.0)?,
                holonomic: flag("holonomic", false)?,
                max_speed: number("max_speed", 1.0)?,
                max_turn: number("max_turn", 1.5)?,
                goal_tolerance: number("goal_tolerance", 0.25)?,
                yaw_goal_tolerance: number("yaw_goal_tolerance", 0.25)?,
                pre_turn: flag("pre_turn", true)?,
                lookahead_s: number("lookahead_s", 0.5)?,
                tight_follow: flag("tight_follow", false)?,
                reverse: flag("reverse", false)?,
            },
            foresee: flag("foresee", false)?,
            accel: number("accel", 1.0)?,
            turn_accel: number("turn_accel", 2.0)?,
            radius,
            map_frame: text("map_frame", "map")?,
            map: Some(text("map", "")?).filter(|m| !m.is_empty()),
            base_frame: text("base_frame", "base_link")?,
            odom_frame: text("odom_frame", "odom")?,
            imu_topic: Some(text("imu_topic", "")?).filter(|t| !t.is_empty()),
            cloud: points.then_some(cloud),
            cloud_z: (number("cloud_min_z", -0.2)?, number("cloud_max_z", 1.4)?),
            cloud_cell: number("cloud_cell", 0.05)?,
            use_goal_yaw: flag("use_goal_yaw", true)?,
            through_tolerance: number("through_tolerance", 0.5)?,
            failure_tolerance: number("failure_tolerance", 5.0)?,
            cmd_vel_topic: text("cmd_vel_topic", "/cmd_vel")?,
            stamped_cmd_vel: flag("stamped_cmd_vel", false)?,
            autostart: flag("autostart", true)?,
            filter_info_topics: filters
                .split(',')
                .map(|t| t.trim().to_owned())
                .filter(|t| !t.is_empty())
                .collect(),
            localise: flag("localise", false)?,
            locate: flag("locate", true)?,
            localise_range: number("localise_range", 3.5)?,
            relocalise: flag("relocalise", false)?,
            scan_match: flag("scan_match", false)?,
            slip_check: flag("slip_check", false)?,
            verify_goal: flag("verify_goal", false)?,
            footprint,
            footprint_padding: padding,
            localisation_padding: number("localisation_padding", 0.0)?,
            max_localisation_padding: number("max_localisation_padding", 0.1)?,
            outline_guard: flag("outline_guard", false)?,
            outline_margin: number("outline_margin", 0.05)?,
            outline_horizon_s: number("outline_horizon_s", 0.6)?,
            use_sim_time: flag("use_sim_time", false)?,
            round: (0..16)
                .map(|k| (f64::from(k) * std::f64::consts::FRAC_PI_8).sin_cos())
                .map(|(s, c): (f64, f64)| [radius * c, radius * s])
                .collect(),
        })
    }

    /// Whether the scan is ever fitted to the map.
    pub fn fits_scans(&self) -> bool {
        self.cloud.is_none() && (self.relocalise || self.scan_match || self.verify_goal)
    }

    /// Whether the map's cells are needed once the brain has them.
    pub fn keeps_map(&self) -> bool {
        self.fits_scans() || self.outline_guard || !self.filter_info_topics.is_empty()
    }
}

/// A command line's words, quotes (' and ") taken off.
fn words(line: &str) -> Vec<String> {
    let (mut out, mut word, mut quote) = (Vec::new(), None::<String>, None);
    for c in line.chars() {
        match quote {
            Some(q) if c == q => quote = None,
            None if c == '\'' || c == '"' => {
                quote = Some(c);
                word.get_or_insert_default();
            }
            None if c.is_whitespace() => out.extend(word.take()),
            _ => word.get_or_insert_default().push(c),
        }
    }
    out.extend(word);
    out
}
