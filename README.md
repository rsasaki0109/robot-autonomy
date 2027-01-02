# robot-stack

**Robot navigation that plans for where people *will be*.** Nav2 plans on a
flat map of where people are now; this stack plans in space and time, from
the robot's own laser to its legs. It waits for a gap, lets people pass,
climbs stairs, crouches under tables and lets robots take turns.

<p align="center"><a href="https://rsasaki0109.github.io/robot-navigation/"><img src="docs/media/og.jpg" width="100%" alt="The live browser demo: a child runs across a robot's way; planning for where people will be (0 contacts) above, seeing them only where they are now (contact) below, beside Nav2's pains, Nav2 against this: runs into people in 54 against 3 of 197 recorded crossings, lost once pushed in 16 against 0 of 32 runs, lost from the start in 33 against 0 of 72, 222 against 23 MB of memory"></a></p>

| **3 vs 54** | **0.5 % vs 26 %** | **Beyond flat** |
|:--|:--|:--|
| collisions against real Nav2 (ROS 2 Jazzy), 197 recorded crowd crossings | of those crossings collide with people forecast, against people where they stand | stairs, crouching, flying over heads, robots taking turns |

**[▶ Try it live in your browser](https://rsasaki0109.github.io/robot-navigation/)** ([日本語](https://rsasaki0109.github.io/robot-navigation/ja.html))
· [Side by side with a costmap](https://rsasaki0109.github.io/robot-navigation/compare.html)
· [71 s video: what a flat costmap cannot plan](https://rsasaki0109.github.io/robot-navigation/beyond_flat.mp4)
· [30 s video](https://rsasaki0109.github.io/robot-navigation/short.mp4)
· [177 s video: fifteen more things a costmap cannot do](https://rsasaki0109.github.io/robot-navigation/seven_more.mp4)

One entry point to the `robot-*` crates, pinned to versions that are built and
tested together.

In three lines:

- **Where people will be, not where they stand.** The robot plans in space and
  time on a forecast of each person. Crossing a room through 197 recorded
  crowds (THÖR), it collides in 3 on its own laser; real Nav2 (DWB) in 54.
- **From words to motion.** "Go to the bedroom upstairs" or "bring me the
  book from upstairs" becomes a mission across floors, waiting for a person
  on the stairs and opening a shut door, in scans of real houses.
- **From sensor to legs.** Simulated laser → tracker → forecast → plan, with
  a Rust brain walking a Go2 in MuJoCo: one crossing in ten collides, one in
  twenty when people step aside.

All of it is in simulation, on recorded people and scanned places; nothing
here has run on a real robot yet.

## Why not Nav2?

- **3 collisions where real Nav2 has 54.** Across 197 recorded crowd
  crossings (THÖR), real Nav2 (ROS 2 Jazzy, DWB) hits someone in 54; this
  planner, seeing only through its own laser and tracker, in 3
  ([below](#on-the-robots-own-laser-not-motion-capture)).
- **People where they will be, not where they stand.** Nav2's costmap keeps
  each person as an obstacle where they are now. Given people that way,
  the same planner collides in 26 % of those crossings; given their
  forecast, in 0.5 %, and arrives just as soon (7.6 s on average).
- **Goes first or waits, on purpose.** It can plan on people who stop for
  it or step aside, and choose to make them wait or to wait itself. Every
  plan also comes with its chance of touching someone along the way.
- **A drop-in for Nav2 on ROS 2.** It answers `NavigateToPose`,
  `NavigateThroughPoses`, `ComputePathToPose`, `FollowPath`, `Spin` and
  `BackUp`: `BasicNavigator`, RViz's Nav2 panel and behaviour trees drive
  it unchanged ([below](#in-ros-2-in-nav2s-place)).
- **Quicker with nobody around too.** In Nav2's own TurtleBot3 sandbox,
  five goals in 48 s against Nav2's 77 s (medians of five runs), though
  nearer the walls (its centre to 0.17 m, Nav2's to 0.29 m, in earlier runs).
- **Less memory and processor time.** On that drive, navigation and
  localisation together peak at 23 MB (19-23) against Nav2's 224 MB
  (223-228), and take 4 % of one core against 65 % (58-74); with the same
  drive on a 100 m x 100 m map, 31 MB (26-31) against 1081 MB (829-1182;
  517 MB with Nav2 as separate processes, one earlier run) and 4 % against
  61 %. Medians of five runs each, in turns on one machine. On an earlier,
  slower one: with people about it is 31-52 MB and 7-18 %
  (Nav2 232-240 MB, 73-86 %). Nav2's default bringup also runs a docking and a
  route server, which the brain lacks. That is the brain and its ROS 2 node,
  both in Rust, reading the map and finding the robot on it included; with
  Nav2's own map server beside them, 42-46 MB and 11-13 %. With the node in
  Python, and AMCL, it is 112 MB and 54 % (on an earlier, slower machine)
  ([output](results/tb3_memory.txt), `scripts/ros2/tb3_memory.py`).
- **Pushed, it still knows where it is.** AMCL looks at the laser only once
  the wheels have turned, and a robot shoved by a person has moved without.
  The ROS 2 node fits every scan to the map itself: with people walking into
  the robot in Nav2's Gazebo world it lost its place in none of 32 runs;
  Nav2 lost it in 16
  ([below](#pushed-by-a-person)).
- **Nobody has to tell it where it starts.** Set down anywhere on Nav2's own
  three maps, 10 m of driving later it knew where it was in 72 of 72 tries;
  AMCL, asked to localise globally, in 39 of 72 with Nav2's parameters.
  Until it is sure it says so instead of guessing
  ([below](#told-nothing-of-where-it-is)).
- **Two settings: the map and the robot's size.** The ROS 2 node finds out
  the rest: topics, frames, clock, velocity type, even how fast the robot
  really goes. Six differing robots, 6 of 6 across a map; Nav2's shipped
  parameters (333 values) drove 1, and all 6 once 2 to 25 values were
  changed for each, 3 of them with an EKF set up too
  ([below](#told-a-map-and-a-size)).
- **Beyond one flat map.** The real Nav2 got up the stairs to a loft in 0 of
  20 starts, also with the stairs drawn free on its map; with its laser
  ignored as well in 20, touching someone in every one. This planner, with
  the ground's height as its map and the same laser: 20, touching someone
  in 1, and in 12 of 100 further starts (told where people are: 0 and 1;
  `cargo run --release --example stairs_laser --features navigation,perception`)
  ([output](results/stairs_nav2.txt), `scripts/ros2/stairs_nav2.py`,
  [video](https://rsasaki0109.github.io/robot-navigation/#stairs)).
  The ROS 2 node does it too, on a Mid-360's point cloud: up there in 100 of
  100 starts, touching someone in 4, in simulation; in 2 on a map of heights it made
  itself when driven round once
  ([how](#stairs-with-the-ros-2-node), [every run](results/stairs_mid360_ros2.txt)).
  With `look` for `laser` that example leans its body back to look up the stairs, and
  looks twice for a safe way: someone touched in 2 of 100 other starts, not
  12 ([video](https://rsasaki0109.github.io/robot-navigation/#look)).
  A quadruped up stairs to a loft and crouching
  under 0.5 m tables, four robots through one door reserving space-time, a
  drone over heads and furniture, goals in words, scanned 3D ground; and
  the planner runs in a browser
  ([try it](https://rsasaki0109.github.io/robot-navigation/)).

Where it is not ahead: nothing has run on a real robot yet. In CrowdBot's
dense market it is not significantly better than a Nav2-style navigator
(31.5 % against 35.9 % of crossings with a contact, at 0.5 m/s), and it
still touches people who walk on regardless: in Nav2's own Gazebo world on
12 of 160 legs (Nav2 55 of 156), and in a corridor one person fills, on 96
of 120. Five goals there take it 54 s (median of 32 runs, all 160 goals
reached; Nav2 59 s in the 19 runs where it reaches all five, 120 goals in
all), but where people give way 57 s against Nav2's 55 s
([below](#touching-people-less)).

## What a costmap navigator cannot do

Nav2 and other costmap navigators plan between coordinates on one flat map,
with people as obstacles where they are now. These crates plan in words,
across floors, in space and time around where people will be, on scanned
3D ground, all in real places (HM3D scans; Gaussian splats from the
photographs of Mip-NeRF 360 and Mega-NeRF's rubble site) and, for the
numbers, with real people (THÖR). Click a GIF for its repository, or
watch them in one [showreel](docs/media/showreel.mp4) (100 s, each scene
with what Nav2 lacks for it; `python3 scripts/showreel.py OUT.mp4`), or the
[montage of how it differs from Nav2](docs/media/nav2_montage.mp4) (60 s:
the same crossing with real Nav2, [Nav2 and the brain among the same
people in Gazebo](docs/media/tb3_duel3d.mp4) (the logged runs put back
into Gazebo and filmed: `scripts/ros2/tb3_render3d.py`,
`scripts/tb3_duel3d.py`; the upper-middle runs of six, the brain with
`--blind-lanes --blind-range 1.5`), a table of the differences, six of them playing at
once; `python3 scripts/nav2_montage.py OUT.mp4`), or its
[upright 36 s cut](docs/media/nav2_short.mp4) for phones
(`python3 scripts/nav2_short.py OUT.mp4`).

Or try the planner in your browser:
[rsasaki0109.github.io/robot-navigation](https://rsasaki0109.github.io/robot-navigation/),
compiled to WebAssembly, in a 3D room you can change: a drone over a crowd
and a counter, people forecast or as they are now (what a costmap holds),
a long robot backing into a bay ([90 s video](https://github.com/rsasaki0109/robot-navigation/blob/main/docs/media/demo3d.mp4);
in it, at the counter, people as they are now arrive sooner).
[Side by side](https://rsasaki0109.github.io/robot-navigation/compare.html),
the same planner told where people will be and given them where they are
now, with height as time: people's forecasts as tubes, a costmap's people
as upright pillars, and the plan rising between them
([84 s video](https://github.com/rsasaki0109/robot-navigation/blob/main/docs/media/compare.mp4):
in a lobby 0 contacts against 5, in a narrow corridor it arrives where the
costmap view stands face to face; at the counter the costmap view is faster).

<p align="center"><a href="https://rsasaki0109.github.io/robot-navigation/"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-navigation/main/docs/media/demo3d.gif" width="70%" alt="In the browser demo, a drone plans over the heads of people standing across a passage, under the ceiling"></a></p>
<p align="center"><a href="https://rsasaki0109.github.io/robot-navigation/compare.html"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-navigation/main/docs/media/compare.jpg" width="100%" alt="The same lobby side by side at 11.8 s, height as time. Left, planning on where people will be: forecasts as red tubes leaning along each person's way, the blue plan rising between them, 0 contacts. Right, planning on where people are now: upright pillars and costmap discs, 4 contacts."></a></p>

<picture>
<source media="(prefers-color-scheme: dark)" srcset="docs/media/thor_collisions_dark.png">
<img src="docs/media/thor_collisions_light.png" width="100%" alt="Collisions on 197 THÖR crossings. People as recorded: real Nav2 MPPI 46.2 %, a Nav2-style navigator 38.6 %, real Nav2 DWB 27.4 %, our planner with people as still obstacles 25.9 %; on a forecast, a Go2 in MuJoCo on its own laser 10.7 % (8.8 % planned for its response), a point robot on its own laser 1.5 %, on motion capture 0.5 %. People who step aside: Nav2-style 16.8 %, still obstacles 17.8 %, Go2 5.2 %, point robot 0 %">
</picture>

Crossing a room through people recorded in THÖR, a point robot that plans
on where people will be collides in 1 to 3 of 197 crossings, and a legged
Go2 in a physics simulator in about one in ten; Nav2, planning on where
they stand, in 54 to 91. When people step aside for the robot, the
costmap navigators still collide in about one in six, the Go2 in one in
twenty, the point robot in none ([details](#without-the-crossings-that-start-in-contact);
`scripts/thor_chart.py` draws it).

<table>
<tr>
<td colspan="2"><a href="https://github.com/rsasaki0109/robot-mission#planning-once-or-replanning-among-people"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-mission/main/docs/media/mission_crowd.gif" width="100%" alt="The same mission planned once, replanned every second, and with people as still obstacles"></a></td>
</tr>
<tr>
<td colspan="2"><b>Replanning on a forecast, not on where people stand.</b> "Go to the kitchen" with people walking about: planned once (left) or replanned with people as still obstacles, as a costmap has them (right), the Go2 walks into someone; replanned every second on a forecast along the floor plan (middle), it goes round. Over 60 such missions: 14 hit someone, against 26 and 30 (p &lt; 0.01).</td>
</tr>
<tr>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-mission"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-mission/main/docs/media/door_upstairs.gif" width="100%" alt="A Go2 told to go to the bedroom upstairs waits for a person on the stairs, climbs and opens the shut door with its arm"></a></td>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-mission"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-mission/main/docs/media/errand.gif" width="100%" alt="A Go2 fetches a book from upstairs and hands it to the person who asked"></a></td>
</tr>
<tr>
<td><b>"Go to the bedroom upstairs."</b> Words, not coordinates; two floors; waits for a person on the stairs; opens a shut door with its arm.</td>
<td><b>"Bring me the book from upstairs."</b> An errand: find a book it can carry and reach, pick it up, bring it down, hand it over.</td>
</tr>
<tr>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-mission"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-mission/main/docs/media/lift.gif" width="100%" alt="A Go2 calls a lift and rides four floors up"></a></td>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-mission"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-mission/main/docs/media/replan.gif" width="100%" alt="The robot finds the bedroom door shut and replans to another bedroom"></a></td>
</tr>
<tr>
<td><b>"Take the lift to the fifth floor."</b> Lift stops from the scan; lift (33.5 s) or stairs (86 s), whichever is sooner.</td>
<td><b>When the map is wrong.</b> The door is shut: the same words again, to the next bedroom upstairs. A costmap robot spins at the door.</td>
</tr>
<tr>
<td width="50%"><a href="#on-the-robots-own-laser-not-motion-capture"><img src="docs/media/thor_sensed.gif" width="100%" alt="One real THÖR crossing driven by real Nav2 with DWB and with MPPI, both hit by people, and by our robot on its own laser and tracker, which arrives without contact"></a></td>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-navigation"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-navigation/main/docs/media/splat_crawl.gif" width="100%" alt="A Go2 crouching under a table-tennis table while two people play"></a></td>
</tr>
<tr>
<td><b>Measured on real people.</b> THÖR, 208 crossings: real Nav2 (ROS 2 Jazzy) collides in 31 % with DWB and 49 % with MPPI, a Nav2-style navigator in 41 %, the same planner on still people in 29 %, a constant-velocity forecast in 5 % (p &lt; 0.0001), and 6 % when it sees only through its own laser and tracker.</td>
<td><b>Posture as an axis.</b> 0.44 m under a table, 0.43 m standing: the Go2 crouches; kept standing, as a 2D planner is, it has no way.</td>
</tr>
<tr>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-navigation"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-navigation/main/docs/media/splat_stairs.gif" width="100%" alt="A Go2 backing down a real staircase to make way for a person"></a></td>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-navigation"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-navigation/main/docs/media/splat_rubble.gif" width="100%" alt="A quadruped walking around a rubble mound"></a></td>
</tr>
<tr>
<td><b>Upstairs, in time.</b> A person is coming down: the Go2 backs off and waits at the foot. Given only where people are now, it is walked into on the stairs.</td>
<td><b>Terrain.</b> A flat costmap goes straight over a 4 m rubble mound (47° slopes); on the reconstructed ground the robot walks round, never steeper than 18°.</td>
</tr>
<tr>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-navigation"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-navigation/main/docs/media/splat_room.gif" width="100%" alt="A drone crossing a living room over people"></a></td>
<td width="50%"><a href="https://github.com/rsasaki0109/robot-navigation"><img src="https://raw.githubusercontent.com/rsasaki0109/robot-navigation/main/docs/media/splat_moved.gif" width="100%" alt="A Go2 with an old map finding a stool gone"></a></td>
</tr>
<tr>
<td><b>Over people, under the ceiling.</b> A drone climbs over two people blocking a real living room; held at 1 m, as a 2D planner is, it waits.</td>
<td><b>Static, quasi-static, dynamic.</b> A stool seen three days ago is a maybe, not a wall: the Go2 goes to look, finds it gone and goes through. A static map goes round.</td>
</tr>
</table>

## Use

```toml
[dependencies]
robot_stack = { git = "https://github.com/rsasaki0109/robot-stack" }
# or everything:
# robot_stack = { git = "https://github.com/rsasaki0109/robot-stack", features = ["full"] }
```

```rust
use robot_stack::{foresight, navigation, manipulation};
```

## Components

| module | feature | crate | repository | what it does |
|---|---|---|---|---|
| `foresight` | always | `robot_foresight` | [robot-foresight](https://github.com/rsasaki0109/robot-foresight) | forecasts of future world states; a pipeline where learned and classical algorithms are interchangeable; tracking |
| `navigation` | default | `robot_navigation` | [robot-navigation](https://github.com/rsasaki0109/robot-navigation) | 3D space-time navigation over a forecast; terrain (slopes, energy, airspace over a DEM); a full classical 2D stack in `planar` |
| `mission` | `mission` | `robot_mission` | [robot-mission](https://github.com/rsasaki0109/robot-mission) | the mission layer: buildings from scan semantics (floors, rooms, stairs), goals in words ("go to the bedroom upstairs"), plans across floors |
| `manipulation` | default | `robot_manipulation` | [robot-manipulation](https://github.com/rsasaki0109/robot-manipulation) | forecast-aware arm motion (path-velocity decomposition) and grasp planning |
| `locomotion` | default | `robot_locomotion` | [robot-locomotion](https://github.com/rsasaki0109/robot-locomotion) | legged walking templates: LIPM/DCM, capture point, ZMP preview, footsteps |
| `planning` | `planning` | `robo_planning` | [robot-planning](https://github.com/rsasaki0109/robot-planning) | motion planning by robot type and task |
| `control` | `control` | `robo_control` | [robot-control](https://github.com/rsasaki0109/robot-control) | robot models, controllers and a simulator |
| `localization` | `localization` | `robo_localization` | [robot-localization](https://github.com/rsasaki0109/robot-localization) | GNSS / LiDAR / odometry localization methods |
| `perception` | `perception` | `factor_tracker_core` (+ `perception::engine` = `factor_tracker_engine`) | [robot-perception](https://github.com/rsasaki0109/robot-perception) | multi-object tracking: 3D LiDAR, 2D camera, camera-assisted LiDAR |
| `bridge` | `perception` | — | this repository | glue between components that do not depend on each other |

`full` enables every feature. The crates are re-exported unchanged:
`robot_stack::navigation::SpaceTimeAstar` is `robot_navigation::SpaceTimeAstar`.
`robot_stack::COMPONENTS` lists the commit of each component this release was
tested with.

```mermaid
graph LR
  stack[robot-stack] --> foresight[robot-foresight]
  stack --> navigation[robot-navigation]
  stack --> mission[robot-mission]
  stack --> manipulation[robot-manipulation]
  stack --> locomotion[robot-locomotion]
  stack --> planning[robot-planning]
  stack --> control[robot-control]
  stack --> localization[robot-localization]
  stack --> perception[robot-perception]
  navigation --> foresight
  mission --> navigation
  manipulation --> foresight
  control --> planning
  localization -. render .-> planning
```

[RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine) is the
simulator these crates came from or are demonstrated in; robot-stack does not
depend on it.

## From a real tracker to a space-time plan

`bridge::forecast_from_tracks` turns `factor-tracker` 3D track snapshots into a
`robot_foresight::ForecastSet`: each confirmed (or lost, still predicted)
track is rolled out at its estimated velocity, and its position covariance
becomes the forecast's initial uncertainty, growing with lookahead.

```rust
use robot_stack::bridge::{forecast_from_tracks, TrackForecastConfig};

let snapshots = tracker.process_batch(&batch)?;          // robot_stack::perception
let forecast = forecast_from_tracks(&snapshots, now_s, 10.0, &TrackForecastConfig::default());
// -> robot_stack::navigation::NavProblem { forecast: Arc::new(forecast), .. }
```

`tests/perception_bridge.rs` tracks a walking person with
`Cartesian3DTracker`, forecasts it and plans across its path.

## Example: a warehouse pick through four crates

```bash
cargo run --example warehouse_pick
```

A mobile manipulator crosses a warehouse aisle past a walking worker, then
picks a box while a coworker's hand is still over the pick table:

1. one second of worker detections go through `foresight::ObstacleTracker`
   and a constant-velocity forecaster;
2. `navigation::default_pipeline` plans the base in space and time against
   that forecast (the full-speed straight line is rejected; space-time A*
   wins);
3. `manipulation::default_grasp_pipeline` picks an antipodal grasp certified
   by IK from the parked base;
4. the reach to the pre-grasp starts when the base arrives and is retimed
   around the hand, which is forecast to be pulled back 1.5 s later.

```text
base: arrives at 7.42 s over 11.12 m; executed against the real worker, closest approach 0.52 m
reach: starts 7.42 s, coworker's hand leaves 8.92 s, arm at the pre-grasp 9.62 s (waited 1.60 s)
```

## Benchmark: does a learned forecaster collide less in a real crowd?

```bash
# data: python3 training/download.py in robot-foresight
cargo run --release --example crowd_crossing --features navigation -- \
    <robot-foresight>/data/eth_ucy <robot-foresight>/models/eth_ucy 12
```

A robot (radius 0.25 m, up to 1.0 m/s) crosses each ETH/UCY scene 10 m
across the main pedestrian flow, through the **recorded** pedestrians. Every
0.4 s it replans with the navigation pipeline on a forecast made from the
last 3.2 s of observations only, then executes 0.4 s of the plan against what
the pedestrians really did; with no certified plan it takes the least risky
one (`SpaceTimeAstar::plan_least_risk`) rather than standing still. A
collision is any moment closer than 0.5 m (robot + pedestrian radii). Same
planner, four world models; the learned forecaster on each scene is the one
trained without that scene. Beside them, the Nav2-style navigator of the
THÖR benchmark (`support/nav2.rs`: costmap of people as seen now, A*, DWA).
40 crossings per scene, 200 per model ([full output](results/crowd_crossing_40.txt)):

| navigator / world model | collisions, all scenes (95 % CI) | collisions, without UNIV (95 % CI) | reached goal (all) | mean time (without UNIV) |
|---|---:|---:|---:|---:|
| Nav2-style (costmap, A*, DWA) | 46.5 % (39.7-53.4) | 38.1 % (31.0-45.8) | 99 % | 12.2 s |
| snapshot (nothing moves) | 57.5 % (50.6-64.1) | 46.9 % (39.3-54.6) | 100 % | 10.0 s |
| constant velocity | 16.5 % (12.0-22.3) | 6.2 % (3.4-11.1) | 99 % | 11.3 s |
| learned | 15.5 % (11.1-21.2) | 7.5 % (4.3-12.7) | 100 % | 11.6 s |
| learned 70 % + constant velocity 30 % | **12.5 % (8.6-17.8)** | **5.6 % (3.0-10.3)** | 100 % | 11.6 s |

The same crossings run under every model, so collisions are compared pairwise
(exact McNemar test on the crossings where only one of the two collided):

| comparison | only the first collided | only the second collided | p |
|---|---:|---:|---:|
| constant velocity vs Nav2-style | 4 | 64 | < 0.0001 |
| Nav2-style vs snapshot | 7 | 29 | 0.0003 |
| constant velocity vs snapshot | 2 | 84 | < 0.0001 |
| learned vs constant velocity | 6 | 8 | 0.79 |
| blend vs constant velocity | 3 | 11 | 0.057 |

- **Planning on a forecast is what matters:** a Nav2-style navigator, reacting
  to where people are every 0.1 s, collides in 38 % of the crossings outside
  UNIV; the same crossings planned on a constant-velocity forecast, in 6 %.
- **UNIV, the dense crowd,** used to defeat every model (every crossing a
  collision: the robot found no certified plan, waited, and was walked into;
  [that run](results/crowd_crossing_40_no_fallback.txt)). With the least
  risky plan instead of waiting: Nav2-style 80 %, constant velocity 58 %,
  learned 48 %, the blend 40 %.
- **The learned forecaster is not (yet) measurably safer than constant
  velocity.** The blend collides least, mostly in UNIV, but against constant
  velocity that is 3 to 11 crossings (p = 0.057); elsewhere they are within
  noise. This matches the forecast metrics: the learned model's most likely
  mode is no better than constant velocity.
- The recorded pedestrians do not react to the robot, so some collisions
  happen in ways real people would avoid.

## Benchmark: a costmap's obstacles or a forecast, indoors (THÖR)

The same question indoors, with a costmap's view of people as the
baseline: `examples/thor_crossing.rs` on
[THÖR](https://zenodo.org/records/3382145) (Rudenko et al., RA-L 2020;
CC BY 4.0), 13 runs of about five minutes in which 9-10 people walk between
goals in a lab, tracked by motion capture (`scripts/thor_tracks.py` fetches
the runs and reduces each helmet to a 2D track at 2.5 Hz).

- **Room:** the lab's furniture is not in the tracks, so the free space is
  where people walked (0.4 m cells within 0.3 m of any tracked person in a
  run of that experiment, the largest connected part); the rest is wall.
- **Crossings:** 16 start times per run, alternating between a crossing
  along the walked space and one across it, both ways. A robot (0.25 m
  radius, 1 m/s) replans every 0.4 s with `SpaceTimeAstar` and executes
  0.4 s against what people really did; a collision is any moment closer
  than 0.5 m. People do not react to the robot. With no plan under the
  risk threshold, the planner returns the least risky one
  (`fallback_risk_weight_s`, 50 s per unit of probability above it per
  second) instead of none, which would leave the robot standing in the
  crowd.
- **World models, same planner:** `static` (everyone where they are now,
  standing still: a costmap's obstacle layer) and `cv` (constant velocity,
  uncertainty growing 0.15 m/s).

<p align="center"><img src="docs/media/thor_replay.gif" width="100%" alt="One THÖR crossing replayed side by side: the robot that treats people as still obstacles walks into a group crossing its path; the one planning on a constant-velocity forecast swings behind them and arrives at the same time without contact"></p>

One of the crossings (`examples/thor_replay.rs`, Exp 1 run 3, crossing
7), the same planner on both sides. Left, people as a costmap has them:
the robot heads straight for the goal and a group walks into its path
(closer than 0.5 m at 3.4 s; 0.38 m of overlap). Right, the same people
forecast 3 s ahead: it swings behind the group and arrives in 4.8 s, never
closer than 0.39 m of clearance. Run without arguments, the example lists
every crossing where only the costmap model collided and the forecast one
arrived: all 51.

208 crossings per model ([full output](results/thor_crossing_16_least_risk.txt)):

| world model | collisions (95 % CI) | reached goal | mean time | mean min clearance |
|---|---:|---:|---:|---:|
| static (costmap obstacles) | 29.3 % (23.6-35.8) | 100 % | 7.6 s | 0.33 m |
| **constant velocity forecast** | **5.3 % (3.0-9.2)** | 100 % | 7.6 s | 0.44 m |

**Paired on the same crossings, only the forecast collided in 1, only the
static map in 51 (exact McNemar p < 0.0001).** Planning on where people
will be cuts collisions in a real indoor crowd to a fifth, and every
crossing still finishes, in the same time.

In 11 of these crossings, someone is within 0.5 m of the robot when it
starts, and 10 of them are still in contact after its first step. Every
model collides in those 10, which makes 4.8 % the floor here. The forecast
collides in one more. [Without them](#without-the-crossings-that-start-in-contact),
every method is compared on the 197 crossings a robot can get through.

### Without the crossings that start in contact

In 11 of the 208 crossings, a recorded person is within 0.5 m of the
start at the first instant (`scripts/thor_start_contact.py`,
[list](results/thor_crossing_16_start_in_contact.jsonl)). Every method
collides there, whatever it does. Leaving them out, on the other 197
([full output](results/thor_crossing_16_without_start_contact.txt)):

| method | people | collisions (95 % CI) | reached | mean time |
|---|---|---:|---:|---:|
| **constant-velocity forecast (`cv`)** | as recorded | **0.5 %** (0.1-2.8) | 100 % | 7.6 s |
| **the robot's own laser and tracker (`tracked`)** | as recorded | **1.5 %** (0.5-4.4) | 100 % | 7.9 s |
| costmap obstacles (`static`) | as recorded | 25.9 % (20.3-32.4) | 100 % | 7.6 s |
| Nav2-style navigator | as recorded | 38.6 % (32.1-45.5) | 100 % | 8.7 s |
| real Nav2, DWB | as recorded | 27.4 % (21.7-34.0) | 97 % | 10.3 s |
| real Nav2, DWB tuned cautious / slow | as recorded | 31.0 % / 41.1 % | 98 % / 94 % | 10.9 / 15.6 s |
| real Nav2, MPPI (default / cautious / slow) | as recorded | 46.2-47.2 % | 97-99 % | 17.8-19.3 s |
| Go2 in MuJoCo, laser and tracker (3 seeds) | as recorded | 10.7 % | 95 % | 10.6 s |
| Go2, planned for a 0.3 s response (3 seeds) | as recorded | 8.8 % | 97 % | 11.3 s |
| `cv` / `tracked` | step aside | **0.0 %** (0.0-1.9) | 100 % | 7.6 / 7.9 s |
| costmap obstacles (`static`) | step aside | 17.8 % (13.1-23.6) | 100 % | 7.4 s |
| Nav2-style navigator | step aside | 16.8 % (12.2-22.6) | 100 % | 8.8 s |
| Go2, laser and tracker (3 seeds) | step aside | 5.2 %, no falls | 100 % | 10.9 s |

The mean time of the Go2 rows is over the crossings that arrived; for the
others it counts 40 s for any that did not.

**On the crossings a robot can get through, the point robot planning on
its own laser collides in 3 of 197; real Nav2 with DWB in 54.** Paired,
only the tracker's robot collided in 1 and only Nav2 in 52
(p = 1e-14). The Go2, legs and all, collides in a tenth of them among
people who do not react, and in a twentieth among people who do.

### When people step aside

The recorded people do not see the robot. With `--react`, each one is
pushed away from it by a social force (Helbing and Molnár 1995: 2.1 m/s²
at contact, 0.3 m range, a third as strong for a robot behind them) and
pulled back onto their recording by a critically damped spring (at most
1 m off it, 1 m/s sideways); the forecast sees where they really went.
Same 208 crossings ([full output](results/thor_crossing_16_least_risk_react.txt)):

| world model | collisions (95 % CI) | reached goal | mean time | mean min clearance |
|---|---:|---:|---:|---:|
| static (costmap obstacles) | 21.2 % (16.2-27.2) | 100 % | 7.4 s | 0.39 m |
| constant velocity forecast | 4.8 % (2.6-8.6) | 100 % | 7.6 s | 0.46 m |

Paired: only the forecast collided in 1, only the static map in 35 (exact
McNemar p < 0.0001). People making room cut the costmap's collisions by
about a third; the forecast's were already few. What is left is
mostly people who would have to step aside faster than 1 m/s or who have
the robot behind them. The reaction model is a simple one of our own
choosing, not fitted to how THÖR's participants react to a robot.

### A Nav2-style navigator

`static` shares the forecast's space-time planner, so it is not how a
costmap navigator drives. `--nav2` adds one built like Nav2's default
stack from `robot_navigation::planar`: a costmap (0.1 m cells) with the
walls and every person as a disc, cleared and marked again every 0.2 s,
inflated 0.5 m; A* replanning the global path every 1 s; DWA (as DWB:
1.7 s rollouts, scored by heading, clearance, speed and path) choosing a
velocity every 0.1 s for a differential-drive base at up to 1 m/s; with no
path or no admissible velocity, it stops.

<p align="center"><img src="docs/media/thor_nav2.gif" width="100%" alt="The same THÖR crossing as above: the Nav2-style navigator drives straight on towards the goal as the group walks into its way and is in contact at 3.4 s; the forecast one swings behind the group and arrives without contact"></p>

The crossing above (`thor_replay --nav2`, Exp 1 run 3, crossing 7): each
0.2 s the costmap has the group where it is (red rings), clear of the
straight way to the goal, so A* and DWA keep driving on it; the group
walks into it and the robot is in contact at 3.4 s, arriving at 6.1 s.
The forecast one swings behind them and arrives at 4.8 s, 0.39 m clear at
the closest. In every one of the 76 crossings where only the Nav2-style
navigator collided, the forecast one arrived.

Same 208 crossings
([output](results/thor_crossing_16_nav2.txt),
[with people who step aside](results/thor_crossing_16_nav2_react.txt)):

| navigator | collisions (95 % CI) | reached goal | mean time | with people who step aside |
|---|---:|---:|---:|---:|
| Nav2-style (costmap, A*, DWA) | 41.3 % (34.9-48.1) | 100 % | 8.7 s | 19.7 % |
| **space-time planner on a constant velocity forecast** | **5.3 % (3.0-9.2)** | 100 % | 7.6 s | **4.8 %** |

**On the same crossings, only the Nav2-style navigator collided in 76 and
only the forecast one in 1 (p < 0.0001; with people who step aside 33 and
2).** It reacts to where people are, every 0.1 s, but nothing in its
costmap says where they will be: it drives into the space someone is
about to walk through, and when the dynamic window has no admissible
velocity it stops in their way. More caution does not fix that (all on the
same crossings, without people stepping aside):

| Nav2-style setting | collisions | mean time |
|---|---:|---:|
| inflation 0.5 m, clearance weight 1 (above) | 41.3 % | 8.7 s |
| inflation 1.0 m | 38.5 % | 8.7 s |
| inflation 1.0 m, clearance weight 3 | 40.4 % | 9.6 s |
| inflation 1.5 m, clearance weight 3 | 38.9 % | 9.4 s |
| inflation 1.0 m, 0.6 m/s | 45.7 % | 13.1 s |

(`NAV2_INFLATION`, `NAV2_CLEARANCE`, `NAV2_SPEED`.) It is a reimplementation
of Nav2's structure with our own planners, not Nav2 itself, and its base
turns where ours does not; but no setting comes near the forecast.

### Real Nav2 (ROS 2 Jazzy)

The same 208 crossings through Nav2 itself: `thor_crossing --export`
writes them (walls, start, goal, people every 0.1 s) and
`scripts/nav2_thor.py` drives `nav2_bringup`'s `navigation_launch.py`
through them. A small simulator owns the clock and plays the recorded
people. It publishes the map, odometry and TF, and a 360-beam laser scan
ray-cast against the walls and people. It drives a differential-drive base
from Nav2's `cmd_vel` (after the velocity smoother and collision monitor)
and sends each crossing as a `NavigateToPose` goal. Nav2's parameters are
its bringup defaults (`scripts/nav2_thor_params.py`), set to our robot:
0.25 m radius, 1 m/s, 2.5 m/s² (DWB's critics are those of Nav2's
multi-robot example). Localization is perfect: no AMCL. Collisions are
scored as above, against the recorded people.

<p align="center"><img src="docs/media/thor_nav2_real.gif" width="100%" alt="One THÖR crossing three times: real Nav2 with DWB is hit at 5.0 s near the goal, real Nav2 with MPPI at 3.0 s by a person crossing its way, and the robot on a constant-velocity forecast arrives in 4.4 s without contact"></p>

One crossing where both of Nav2's controllers were hit and the forecast
one was not (Exp 3 run 3, crossing 3; `scripts/nav2_thor.py` with
`NAV2_TRACE_DIR` records each run, `thor_replay --real` draws it; Nav2's
global path is the faint line). MPPI keeps to its path as someone walks
across it and is hit at 3.0 s. DWB is hit at 5.0 s, just short of the goal,
by a person walking towards it. The forecast one goes first and arrives in
4.4 s, 0.36 m clear at the closest.

All 208 crossings
([output](results/thor_crossing_16_nav2_real.txt),
[MPPI](results/thor_crossing_16_nav2_real_mppi.jsonl),
[DWB](results/thor_crossing_16_nav2_real_dwb.jsonl),
[ours](results/thor_crossing_16_outcomes.jsonl)):

| navigator | collisions (95 % CI) | reached goal | mean time | mean min clearance |
|---|---:|---:|---:|---:|
| Nav2, MPPI controller | 49.0 % (42.3-55.8) | 98 % | 17.7 s | 0.13 m |
| Nav2, DWB controller | 31.2 % (25.3-37.8) | 97 % | 10.3 s | 0.30 m |
| Nav2-style (above) | 41.3 % (34.9-48.1) | 100 % | 8.7 s | 0.29 m |
| static (costmap obstacles, our planner) | 29.3 % (23.6-35.8) | 100 % | 7.6 s | 0.33 m |
| **space-time planner on a constant velocity forecast** | **5.3 % (3.0-9.2)** | 100 % | 7.6 s | 0.44 m |

**On the same crossings, only Nav2 with DWB collided in 54 and only the
forecast one in 0 (p < 0.0001); with MPPI, 91 and 0.** Real Nav2 does no
better than our Nav2-style reimplementation or our planner on a costmap's
view (DWB against `static`: 25 and 21, p = 0.66). Its costmap and
controllers see people as they are now, so it fails the same way.
`scripts/nav2_compare.py` pairs the runs.

More caution does not help Nav2 either. Each setting below ran all 208
crossings ([output](results/thor_crossing_16_nav2_real_tuning.txt)).
"Cautious" is a 1.0 m inflation radius instead of 0.7 m and a cost scaling
factor of 2 instead of 3, in both costmaps, with the local costmap updated
at 10 Hz instead of 5 Hz. It also weights the obstacle critic more heavily:
DWB's `BaseObstacle.scale` goes from 0.02 to 0.2 and MPPI's `CostCritic`
weight from 3.81 to 10. The flags are in `scripts/nav2_thor_params.py`.

| Nav2 setting | collisions (95 % CI) | reached goal | mean time | only Nav2 collided / only the forecast |
|---|---:|---:|---:|---:|
| DWB, defaults (above) | 31.2 % (25.3-37.8) | 97 % | 10.3 s | 54 / 0 |
| DWB, cautious | 34.6 % (28.5-41.3) | 98 % | 10.8 s | 61 / 0 |
| DWB, cautious, 0.6 m/s | 44.2 % (37.6-51.0) | 95 % | 15.5 s | 81 / 0 |
| MPPI, defaults (above) | 49.0 % (42.3-55.8) | 98 % | 17.7 s | 91 / 0 |
| MPPI, cautious | 50.0 % (43.3-56.7) | 99 % | 19.0 s | 93 / 0 |
| MPPI, cautious, 0.6 m/s | 49.5 % (42.8-56.3) | 98 % | 19.1 s | 92 / 0 |
| **forecast** | **5.3 % (3.0-9.2)** | 100 % | 7.6 s | |

No setting is better than the defaults. Driving slower makes DWB worse
(44.2 % against 31.2 %, p = 0.0009), because it stays longer among people
who walk into it. A bigger margin around where people are now does not
keep the robot out of where they will be. Caveats: MPPI is slow on these
crossings (17-19 s against 10 s for DWB), and none of these settings
crosses as fast as ours.

### On the robot's own laser, not motion capture

Everything above forecasts from the motion-capture tracks: no robot sees
that well. `--tracked` (`--features navigation,perception`) gives the
robot its own senses, the same kind of laser Nav2 had, and plans on what it
tracks (`examples/support/sense.rs`). Collisions are scored against the
recorded people, as above.

1. **Laser:** a 2D laser on the robot, 10 scans a second. Each beam stops at
   the first wall or person, so people hide each other.
2. **Detector:** a beam is on a person when it ends at least 0.2 m short of
   where the known map's walls would stop it. Neighbouring such points make
   a cluster, and a cluster up to 1.2 m wide is one person. Two people
   walking close together are one detection.
3. **Tracker:** `robot-perception`'s `Cartesian3DTracker`, a constant-velocity
   Kalman filter with track lifecycle, is fed every scan.
4. **Forecast and plan:** `bridge::forecast_from_tracks`, then the same
   space-time planner with the least-risk fallback.

<p align="center"><img src="docs/media/thor_sensed.gif" width="100%" alt="The crossing of the real Nav2 GIF again: Nav2 with DWB and MPPI are hit by people; on the right the robot sees with its own knee-height laser (yellow hits on people's legs), tracks them, forecasts their tracks (red) and waits for the group, arriving in 8.0 s without contact"></p>

The crossing of the real Nav2 GIF, with the right panel now on the robot's
own knee-height laser. Yellow dots are its beams on people's legs; the red
lines are where the tracker's tracks go in 3 s. It waits for the group to
pass and arrives in 8.0 s, 0.62 m clear at the closest.

Same 208 crossings, three lasers
([default](results/thor_crossing_16_tracked_default.txt),
[legs](results/thor_crossing_16_tracked_legs.txt),
[harsh](results/thor_crossing_16_tracked_harsh.txt)). "Detected" is the share
of people within 5 m with a detection within 0.5 m in a scan. No detection
was false.

| what the forecast is made from | collisions (95 % CI) | mean time | people detected | detection error |
|---|---:|---:|---:|---:|
| motion capture (`cv` above) | 5.3 % (3.0-9.2) | 7.6 s | all | 0 |
| laser at body height: 360 beams, 8 m, 2 cm noise | 6.2 % (3.7-10.4) | 7.9 s | 93.8 % | 3.4 cm |
| laser at knee height: each person is two swinging legs | 5.8 % (3.3-9.8) | 8.6 s | 98.4 % | 11 cm |
| knee height, 180 beams, 5 m, 5 cm noise | 6.7 % (4.1-11.0) | 8.8 s | 93.8 % | 11 cm |
| *for comparison: real Nav2, DWB, on the same kind of laser* | *31.2 %* | *10.3 s* | | |

**On its own laser the robot is as safe as on motion capture.** Against the
motion-capture `cv` it collided in 2, 2 and 3 crossings where that did not,
and that did in 0, 1 and 0 where it did not (p ≥ 0.25). Missed and merged
detections, noise and occlusion cost some time, up to 1.2 s per crossing,
but not safety.

What the sensing leaves out: the people are discs or pairs of discs, with
no clutter, bags or furniture. Localization is perfect, as it was for Nav2.
The laser is simulated from the recorded people, since a recorded laser
would see from the recording robot's place, not ours.

### In ROS 2, in Nav2's place

`scripts/ros2/brain_node.py` puts the same brain on ROS 2. It answers Nav2's
own `NavigateToPose` and `NavigateThroughPoses` actions (and `/goal_pose`),
the planner's `ComputePathToPose`, the controller's `FollowPath` and the
behaviours `Spin`, `BackUp` and `DriveOnHeading`, so whatever drives Nav2
(RViz's Nav2 panel, `BasicNavigator`, a behaviour tree's action nodes) can
drive it. It reads `/map`, `/scan`, `/odom` and TF
(`map` → `base_link`) and writes `/cmd_vel` and `/plan`. Behind it,
`examples/nav_brain.rs` takes any occupancy grid and laser, tells people
from the map's walls, tracks them, and plans in space and time around
where they will be. Between plans the node follows the plan, as a
differential drive or, with `holonomic:=true`, sideways too (a legged
robot such as the Go2).

```bash
cargo build --release --example nav_brain --features navigation,perception
python3 scripts/ros2/brain_node.py --ros-args -p use_sim_time:=true \
    -p brain:=target/release/examples/nav_brain -p brain_args:="--radius 0.25 --limits 1,0,0,1.5"
python3 scripts/nav2_thor.py thor_crossings.json results.jsonl   # the simulator real Nav2 ran in
```

**The same node in Rust**, `ros2/brain_node`, takes the same parameters and
topics and answers the same actions in 18-23 MB and 4-6 % of a core, keeping the
robot on the map as well, instead of
63 MB and 28 % (three times that until it, too, took what has come every
10 ms instead of waking for each message). It is a
workspace of its own, since it needs a ROS 2 install to build ([r2r](https://github.com/sequenceplanner/r2r);
[its own CI](.github/workflows/ros2.yml)):

```bash
source /opt/ros/jazzy/setup.bash
(cd ros2/brain_node && cargo build --release)   # a minute; then run it with the arguments above:
ros2/brain_node/target/release/brain_node --ros-args -p use_sim_time:=true ...
```

With `-p map:=FILE.yaml` it reads the map's file itself (Nav2's YAML and a
PGM) and needs no `map_server`; `/map` is then published once somebody
listens, RViz for instance. Every cell is as `map_server` has it, on the
three maps Nav2 ships and in every mode (`scripts/ros2/map_file_check.py`).
Other images, and `map_server`'s services (`/map_server/map`, `load_map`),
need Nav2's: leave `map` out. On the drive below with nobody about it takes
navigation and localisation together from 46 MB and 11-12 % of a core to
23 MB and 5-6 % (26-31 MB and 6-7 % with the 100 m map).
`tb3_brain.launch.py` does so; `map_server:=true` has Nav2's instead. Among
people, 64 paired runs in Gazebo: 318 of 320 goals reached against 320 with
`map_server`, people touched on 43 legs against 45, the robot tipped over in 7
runs against 1. Of those, 5 against 0 were in the first 32 pairs; the second
32, run to tell whether that was chance (rule set before: at most 2 more),
had 2 against 1. With 32 earlier runs each it is 10 against 2 in 96
(p = 0.03), so a real difference is not ruled out; the map is the same cell
for cell and no cause is known
([output](results/tb3_people_compare.txt)).

Once built, the launch files here start it in place of `brain_node.py`
(`node:=python` for the other). Held against that one: the velocities and
the scan's fit to the map on made-up cases (`scripts/ros2/brain_node_check.py`),
what each sends the brain from the same messages
(`scripts/ros2/brain_node_frames.py`), and Nav2's parts below
([output](results/nav2_dropin_check_rust.txt)). In both a
scan waits up to 0.1 s for the transform of its own time, which mostly comes
some milliseconds later; placed by the latest one, it would be out by what
the robot has turned since. The Rust one can also do
without `robot_localization`: with `imu_topic:=/imu` it joins the wheels'
speed (`/odom`) and the gyro's turn rate itself and publishes `odom_frame`
-> `base_frame` (nothing else may), as far off after 17 m as the EKF was
(0.23-0.27 m against 0.22-0.23, two runs each). `tb3_brain.launch.py` does
so with this node; `ekf:=true` brings the EKF back.

**What drives Nav2 drives it** ([output](results/nav2_dropin_check.txt)).
The node is a lifecycle node that Nav2's own `lifecycle_manager` starts,
pauses and resumes (`autostart:=false`; `bond_timeout: 0.0` for the
manager). It answers `navigate_to_pose` and `navigate_through_poses` with
Nav2's feedback, takes goals in any TF frame and turns to their heading at
the end, and fails a goal it cannot plan for with ComputePathToPose's error
codes. `scripts/ros2/nav2_dropin_check.py` drives it with Nav2's
unmodified `BasicNavigator` and `waypoint_follower` in an empty THÖR room:
- `waitUntilNav2Active`;
- `goToPose` with a heading and its feedback;
- a goal in `base_link`;
- `cancelTask`;
- `goThroughPoses`;
- `followWaypoints`;
- a goal in a wall (FAILED, GOAL_OCCUPIED);
- pause and resume;
- `getPath` (ComputePathToPose: the brain's path, around where people will
  be, without moving the robot; GOAL_OCCUPIED into a wall);
- `followPath` along that path (FollowPath, with its feedback);
- `spin` 90°, `backup` 0.3 m, `driveOnHeading` 0.3 m, each within a few
  degrees or centimetres, and a spin past its time allowance (TIMEOUT).

The behaviours drive blind, as Nav2's do without their own costmap check:
put Nav2's `collision_monitor` in front of the robot (below) to stop them
short of things.

**Nav2's safety layer around it**, in the same run:
- **Collision monitor.** Nav2's own `collision_monitor` sits between the
  brain's velocity (`cmd_vel_topic:=cmd_vel_smoothed`) and the robot, as in
  Nav2's bringup. Something appears 0.45 m in front of the moving robot,
  inside the monitor's stop zone (0.5 m). The monitor passed none of the
  brain's forward commands, and the robot stopped short of touching. The
  stop zone has to allow for the robot's travel while the monitor sees and
  stops: with the obstacle 0.3 m ahead and the zone 0.4 m, the robot ran
  5 cm into it.
- **Keep-out and speed zones** in Nav2's costmap filter format: masks from
  Nav2's `map_server`, announced by its `costmap_filter_info_server`, read
  with `filter_info_topics`. The robot went round a keep-out zone across
  its way. In a 30 % speed zone it kept to the limit once inside: the
  limit holds where the robot is, as with Nav2's speed filter, so it
  enters at speed and slows within a control step. The brain also plans
  at that speed there.
- **Footprint**, as Nav2's costmaps take it: the `footprint` parameter
  (`"[[x, y], ...]"`, with `footprint_padding`), a new outline on the
  `footprint` topic while running (geometry_msgs/Polygon; an empty one goes
  back to round), and the outline in use where the robot is on
  `published_footprint`, which Nav2's collision_monitor can follow with
  `footprint_topic`. The brain checks the polygon at each move's heading,
  as Smac does, rather than a circle round it (`--footprint` in
  `nav_brain`; `robot_navigation::Footprint`). Checked so far without a
  simulator, then in Gazebo ([output](results/footprint.txt)):
  - Planning from (1, 1) to (5, 3) through a 0.7 m door: the 0.8 m x 0.3 m
    outline plans, a 1.2 m x 0.9 m one finds no way, and `[]` goes back to
    round.
  - Over ROS: a Polygon sent on `footprint` reaches the brain padded, and
    `published_footprint` turns with the robot.

  In Gazebo (TB3 sandbox, a virtual 0.8 m x 0.3 m load on the robot), the
  plans are now clear of walls: replaying a recorded run, plans whose
  outline met a wall went from 26 of 70 to 2 of 64, after making a
  differential drive face the way it moves, checking turns on the spot and
  checking the last leg into the goal. The robot's motion is not yet safer
  for it, though. It put the load in a wall in 10.9% and 21.7% of scans
  (two runs), against 11.3% without a footprint: AMCL's error (0.06 m
  median, up to 0.16 m) and corner-cutting by the follower eat the few
  centimetres the plans leave. Padding the outline by 0.05-0.1 m leaves no
  way through this sandbox. A near-wall cost for the outline (`--clearance`
  with a footprint) and a guard on the follower (`outline_guard`, off by
  default) followed. Neither has made the load safer yet: in three guard
  versions, once the outline overlapped a wall the planner found no clear
  state next to it, and the goals after failed. With the guard,
  `--clearance 0.1` did better than without it in both pairs (9.8% vs
  22.7%, 37.9% vs 53.9% of scans), two runs each. The planner now backs
  out of a start whose outline overlaps a wall (replayed, "no solution"
  fell from 28 of 75 requests to 0). A correction: those Gazebo runs went
  to the sandbox's corners (a bug in tb3_compare.py, fixed), two of which
  cannot hold this load at all, so their failures were partly the goals'.
  On goals that fit, the load stayed out of walls on 99% of scans with or
  without a footprint, at the same speed (48-50 s): no gain shown there
  yet. In tight places (the gaps between the pillars, goals facing out),
  with a goal heading the plan now respects (it backs in rather than
  turning round inside), the brain reached 15/15 in about 20 s with the
  load in a wall on 1.4-3.3% of scans; Nav2's defaults 15/15 in about
  52 s at 14-16%, and Nav2 set up with the same footprint (Smac Hybrid,
  MPPI checking it; untuned, on 4 cores) 3/15. But the brain stops 0.25 m
  short, at a gap's mouth, where Nav2 goes in to 0.1 m, and a round
  brain kept the load off the pillars as well as the footprint one. Told
  to stop within 0.1 m it missed the tightest gap, as it moved the goal
  off the walls by the robot's radius; with a footprint it now moves it
  by the outline's inscribed radius only, and reached 15/15 to 0.1 m in
  23-28 s (Nav2 52 s), the load in a wall on 5-18% of scans (Nav2
  14-16%): mostly turning at a gap's mouth, where AMCL's error (up to
  0.125 m) is more than the margin the plan leaves. A margin from AMCL's
  covariance (`localisation_padding`, off) made it worse (0-2/5 goals):
  AMCL's sigma here is 2-4 times its real error and nearly constant, so
  it closed the gaps. Fitting the scan to the map does measure it (its
  offset from AMCL's pose follows AMCL's true error, correlation 0.92, and
  the pose it finds is 0.03 m from the truth against AMCL's 0.05-0.16 m),
  so `scan_match` (off) plans and follows from that pose: over 6 runs
  each it stopped nearer the goal (0.08 m against 0.12 m median) and put
  the load in a wall somewhat less (median 6.6% against 9.2% of scans,
  but the runs overlap). What is left is the follower lagging the plan
  while backing in, not the localisation. `tight_follow` (off) follows
  the path, not the clock, and turns on the spot as the planner checks:
  with scan_match, median 5.0% (worst 11.2% against 17.7%), but slower
  and not significant over 6 runs (p = 0.13). The plan now says which
  way it faces at each point, and tight_follow backs where the plan does
  rather than nosing into a gap and turning round in it: every run 4.7-7.6%
  (median 6.1, no better than 5.0; not significant). In the last 0.15 m
  it holds the goal's heading and closes the gap along the body rather
  than turning to point at a goal a few centimetres aside: median 2.9%,
  30-33 s a run, but two runs of six at 7.9 and 9.2% (p = 0.063 against
  neither). Still to do: the turn where the robot stops short of the
  goal, a trailer's hitch angle, and outlines that change along the plan
  (after a pickup).

Not there yet: costmap services, `compute_path_through_poses`, `wait` and
`assisted_teleop`, a collision check of its own in the behaviours, and
`navigate_through_poses` planning through all the poses at once (it goes
to one after the other). The keep-out mask's lethal cells (100) are walls;
lower values are ignored.

**A time budget.** `--plan-budget-ms 200` bounds every plan: the search
stops after that much wall time and, short of the goal, the robot takes
the safe start of a plan toward it (`plan_partial` in the reply) instead of
none. On CrowdBot's two recordings
([output](results/crowdbot_plan_budget.txt)) the slowest plan went from
1215 ms to 208 ms (95th percentile 911 to 201 ms), the 10 plans that had
failed (16 with `--split`) all got a start, and the conflicts with the
recorded people did not grow on the plans both made (paired, within 1 s:
none only one way or the other; within 3 s: 4 only without the budget, 0
only with it).

**On Nav2's own TurtleBot3 simulation** (Gazebo, `tb3_sandbox`, the
waffle, Nav2's map and AMCL), five goals one after another under the same
conditions ([output](results/tb3_gazebo_compare.txt)):
`scripts/ros2/tb3_compare.py nav2|brain` runs Nav2's
`tb3_simulation_launch.py` as it ships, or `tb3_brain.launch.py` (the same
simulation and localization, the brain in Nav2's navigation's place).

| TB3 sandbox, 5 goals, 3 runs each | reached | time | path | nearest the centre came to a wall | nearest laser return |
|---|---:|---:|---:|---:|---:|
| Nav2 (MPPI, defaults, 0.5 m/s) | 15/15 | 85.9 s (72.7-111.4) | 18.1 m | 0.29 m | 0.32 m |
| this brain (0.5 m/s, `tb3_brain.launch.py`) | 15/15 | **49.6 s** (46.8-54.2) | 17.0 m | 0.29 m | 0.19 m |

(The brain row is the launch file's earlier defaults. Its current ones took
50 s (48.5-52.3) on 17.1 m, 15/15, and came nearer the walls, the centre to
0.17 m: `results/tb3_people_compare.txt`.)

There are no people in this world: here Nav2 is on home ground. The brain
gets there sooner on shorter paths, its centre keeps as far from the
walls as Nav2's, but its laser comes nearer things. The laser is not at
the waffle's centre and the body is not round, so this is most likely
the heading it passes things at (not checked further).

Getting there took three things ([output](results/tb3_gazebo_compare.txt)):
- **Pillars are not people.** The brain first took the round pillars'
  edges for people (2-3.5 tracks a frame in an empty world with the
  tracker's defaults, 1.3 with the CrowdBot settings), and went round
  where they "might walk": 70.9 s and 22.7 m. Those tracks sat on the
  map's walls (within 0.04-0.11 m of them): returns from the pillars and
  walls landing short of where the map has them, most likely from the
  localisation or the scan's timing being a little off (not checked
  further). With `--wall-margin 0.15` a return within 0.15 m of a map wall
  is the wall, and no track centred that near one is a person (a person's
  centre is a body's half-width from any wall): 0.3 tracks a frame. It is
  off by default: on CrowdBot's markets
  ([output](results/crowdbot_wall_margin.txt)), where the map is made from
  the recording and has people who stood still in it, it lost 1-2 points
  of recall (37.8 to 35.6 %, 17.5 to 16.4 %) for 0.3-2.7 points of
  precision, with the same conflicts.
- **Room was lost in following, not planning.** The plans keep 0.35 m
  between the centre and the walls (the radius and half a cell's
  diagonal; `scripts/ros2/tb3_plan_clearance.py`), the robot came to
  0.26 m. Steering for where the plan will be 0.8 s ahead instead of 0.5 s
  (`lookahead_s`, the launch file's default) brought it to 0.29 m, and
  faster (56.5 to 49.6 s); 0.2 s and 0 lost more room (0.21 and 0.15 m).
  `brain_node.py`'s own default stays 0.5 s, which the THÖR results use.
- **A clearance cost, as Nav2's inflation.** `--clearance M` makes the
  planner keep M beyond the radius where there is room (a cost, not a
  limit). On the plans alone, 0.3 m took the share of the way within
  0.45 m of a wall from 80 to 58 % at the same length; between the
  pillars there is no more room to keep, and in the simulation it did
  not change the nearest approach (0.25 m with lookahead 0.5 s), so the
  launch file leaves it off.

**With people walking in it, Nav2 was faster at first, and both touch people**
([output](results/tb3_people_compare.txt)). `tb3_compare.py --people`
(`scripts/ros2/tb3_people.py`) puts three people (cylinders) in the
same world, walking to and fro at 0.8 m/s along the corridors between
the pillars, by the sim clock, not reacting to the robot; the robot goes
to the corners, off their lanes:

| TB3 sandbox, 3 walking people, 5 goals, 3 runs each | reached | time | path | nearest a person came | legs touching (time) |
|---|---:|---:|---:|---:|---:|
| Nav2 (as it ships) | 15/15 | **58.3 s** (57.6-58.7) | 17.0 m | 0.23 m | 5 of 15 (2.0 s) |
| this brain (`collision_monitor:=false`) | 15/15 | 87.2 s (81.5-91.8) | 30.9 m | 0.03 m | 9 of 15 (24.1 s) |

(Touching: centres under 0.42 m, Nav2's robot radius and a person's.)
**These were scored by AMCL's pose**, where the robot believed it was.
Scored since by where Gazebo has it (`tb3_robot.py`), Nav2 touched no
one in its first run (57.0 s) but 4 of 15 legs in three (13 of 15 goals,
one leg failed in 0.15 s, one after 10 s pushed by a person), and the brain (IMU heading, `slip_check`) reached
10 of 15 goals in three runs, saying SUCCEEDED on all 15 but stopping up
to 4.1 m off, in 136 s a run, 9 of 15 legs touching; with `--radius 0.22`
13 of 15 in 67.3 s a run, still 9 legs touching, mostly standing and
turning in a person's lane while the person walked into it (none of
`--sigma-growth`, `--limits`/`--response` or `--person-radius` fixed
that: `results/tb3_people_compare.txt`). Backing up instead of turning
round (`reverse:=true`, new) mostly stopped the turning on the spot; over
six runs each it reached 28 of 30 goals in 69.8 s a run, 14 of 30 legs
touching (21.2 s), Nav2 24 of 30 in 83.6 s, 10 of 30 legs (24.6 s).
Charging the planner for where it has seen people walk (`nav_brain
--flow-cost 1.5`, new) reached 29 of 30 in 81.8 s a run, 12 legs touching
(22.3 s): fewer on the legs after the first, but not by more than the
runs vary, and slower.
Planning for a body that takes 0.3 s to change speed and backs up
(`--response 0.3 --limits 0.5,0,0.5,1.9`) gave the fastest runs yet
(median 56.7 s), but in two of six a person pushed the robot and its
pose went 0.7-3.3 m wrong; the first leg, where the robot meets a
person at the first lane every run, still touched in 5 of 6.
In those two runs a person had most likely knocked the robot over (its
laser saw the floor); `tb3_compare` now records the lean. Checking the
scan fits the map before SUCCEEDED (`brain_node verify_goal:=true`, new)
never fired in three runs; kidnapped, the robot's pose slid to the
sandbox turned half round, where the scan fits as well, so it passed.
Keeping to the last plan when a new one turns back (`nav_brain
--commit`, new) did not help: it seldom applied, and the first leg
touched as often.
Neither did room ahead of a walking person (`--lead-s`): on the first
leg the person in the second lane is first tracked only 1 m and 0.8-1.0 s
before the contact, too late for any plan of the people it tracks.
Assuming someone hidden at blind spots only where people have been seen
walking (`--blind-speed 0.8 --blind-lanes`, new) reached all 30 goals
with the least contact of any run (3.1 s a run, Nav2 4.1 s), but took
141 s a run against 57.5 s.
Looking for the hidden only within 1.5 m (`--blind-range 1.5`) kept
that and was faster than Nav2: all 30 goals in 77.7 s a run (Nav2 24 of
30 in 83.6 s), touching 2.2 s a run (Nav2 4.1 s) on 11 of 30 legs (Nav2
10), the best so far among people who do not give way. Among people
who give way the same set touched no one, 15 of 15 in 77.0 s a run
(Nav2 55.8 s), and told how they give way (`--give-way 0.8`) 57.9 s,
also with no contact; with no people 40.8 s (Nav2 85.9 s, the old
defaults 49.6 s). It did no worse than the old defaults anywhere, so it
became `tb3_brain.launch.py`'s default (`reverse:=true imu:=true` and
its `BRAIN_ARGS`; the runs below used the old ones unless they say).
Its `--wall-margin` is now 0.25 (was 0.15): tracks 0.16-0.25 m from the
walls, returns from the walls, stood 0.5 m beside the robot's way in
the slow legs, and the walking people come no nearer the walls than
0.30 m. Three interleaved pairs among people who give way: 83.4 s a run
against 106.0 s, faster in each pair (68.0-110.6 s against 91.1-127.6 s;
the runs spread a lot from batch to batch), with no contact; among people
who do not give way and with no people about the same as before. It
also takes a person on the scan as the 0.2 m circle best through their
points (`--fit-radius 0.2`), not their points' mean pushed 0.2 m from the
robot: replaying six runs, their tracked walking direction was a median
7.2 degrees off (10.4 before) and over 30 degrees off 7.5 % of the time
(11.9 %); live, among people who give way 80.8 s a run against 109.4 s
(three interleaved pairs, faster in two), and among people who do not
15/15 in 79.1 s, touching on 5 of 15 legs for 6.8 s in all.
Run again with the node in Rust, in turn with Nav2: among people who give
way 70 s (median of six runs) against Nav2's 55 s, no one touched by
either; among people who do not, twelve runs each, 84 s against 64 s, 56 of
60 goals really reached against 51 (within what the runs vary), touching on
28 legs (53.0 s) against 20 (28.6 s). One more run of the brain drove 4
minutes without reaching its first goal, and `tb3_compare.py` used to throw
such runs away, so those above may hide some. So the lead over Nav2 above
did not come again. The Python node could not be told from the Rust one.

All of those runs start the people at the same places. Started at 16
different ones (`TB3_PEOPLE_START`), people who do not give way, and with
what made the brain touch them mended (it took the robot to turn and speed
up at once: `foresee:=true`, new, plays 405 commands forward as the robot
really moves and takes the one nearest the plan and off people;
`--turn-at-walls` has a person turn before the wall they walk towards):

| 16 starts each, 5 goals | goals really reached | first leg touched | legs touching (time) | median time, all runs | runs reaching every goal |
|---|---:|---:|---:|---:|---:|
| Nav2 (as it ships) | 59/80 | 9/16 | 29 of 76 (133.4 s) | 86 s | 9, median **58 s** |
| this brain before | 78/80 | 12/16 | 32 of 80 (48.7 s) | 75 s | 14, median 75 s |
| this brain after | 77/80 | **5/16** | **18 of 80** (24.4 s) | 78 s | 13, median 72 s |

Half the contacts of before in the same time (p = 0.04), not none.
Against Nav2 it touched people for less time (p = 0.03); the number of
legs does not differ surely (p = 0.18). The person is taken to turn 0.55 m
before a wall, which is what this world's people do; in a light simulator
(`scripts/ros2/tb3_light.py`, 48 more starts) 0.35 or 0.75 m did no worse
than the runs vary. Among people who give way it took 63 s (before 69 s), no one
touched; with no one about 50 s (before 47 s). In a corridor one person
wide it touched on fewer legs but was slower: pushed by the person, the
robot lost its place on the map, as before; that is mended since:

#### Pushed by a person

The place on the map is now kept (`localise:=true`, the default of
`tb3_brain.launch.py` with the Rust node): the node fits every scan to the
map, five a second, whether the wheels have turned or not, and AMCL is not
started. The same 16 starts, people who do not give way:

| 16 starts each, 5 goals | goals really reached | pose ever > 0.35 m off | legs touching (time) | median time, all runs |
|---|---:|---:|---:|---:|
| Nav2 (as it ships) | 59/80 | 8/16 runs | 29 of 76 (133.4 s) | 86 s |
| this brain with AMCL | 77/80 | 6/16 | 18 of 80 (24.4 s) | 78 s |
| this brain, `localise` | **80/80** | **2/16** | 19 of 80 (29.5 s) | 78 s |

In the corridor it reached 50 of 50 goals in 92 s (median of ten runs),
with AMCL 24 of 30 in 169 s. Both times it was lost it had been tipped right
over, and it found itself again after 12 and 33 s. It touches people no
less, and Nav2 was still the quicker where it reaches everything (58 s
against 78 s). Among people who give way it took 70 s, no one touched
(58-89 s, three runs); with no one about 48 s. It is the fourth version,
chosen on these starts; two of the others tipped over more often
([all of them](results/tb3_people_compare.txt)).

#### Told a map and a size

```bash
brain_node --ros-args -p map:=FILE.yaml -p radius:=0.22   # or footprint:="[[x, y], ...]"
```

Given its size and no `brain_args`, the Rust node looks for the rest on ROS
before it starts (`ros2/brain_node/src/found.rs`) and says what it found:
the laser's and the odometry's topics, their frames, whether time is
simulated, whether `/cmd_vel` is taken as a Twist or a TwistStamped, and
whether somebody gives odometry -> base on TF. If nobody does, the node does,
with an IMU's gyro where there is one. What is missing it names, with what
would bring it ("where the laser sits, TF base_link -> laser: is
robot_state_publisher running?"). It drives at 0.5 m/s at most (`max_speed`);
steadily slower than told, it takes that for its top speed from then on. Any
parameter given is kept to. With two lasers or odometries it takes `/scan`
and `/odom`, or the first by name; say `scan_topic`, `odom_topic` for
another.

Six robots made to differ in all that, each sent 8.4 m across a map of two
rooms from a place it is not told ([video](https://rsasaki0109.github.io/robot-navigation/six.mp4),
made by `scripts/bare_video.py`; [output](results/bare_check.txt),
`scripts/ros2/bare_check.py`, in CI; a laser cast through the map, no
simulator), and the same six with Nav2's bringup, which was also told where
they start and whether time is simulated:

| robot | this node, map and radius | Nav2 as shipped, and the radius | Nav2 with the robot's names put in | values changed (radius: 2) |
|---|---:|---:|---:|---:|
| named as the TurtleBot3 | 27 s | 33 s | 33 s | 2 |
| other topics, frames, TwistStamped | 26 s | no | 73 s | 25 |
| nobody gives odom -> base | 27 s | no | 33 s | 7 and an EKF |
| likewise, an IMU mounted askew, 0.2 m/s at most | 51 s | no | 66 s | 4 and an EKF |
| likewise, an IMU without a gyro | 25 s | no | 33 s | 4 and an EKF |
| laser on TF late, TwistStamped | 34 s | no | 37 s | 9 |

Set up, Nav2 drives them all: the difference is the setting up. The times
are from starting the software; one run each. In Nav2 a topic can be
remapped instead of changed in the parameters.

In Gazebo's TurtleBot3 world, told the same two and no initial pose: 15 of 15
goals, 49-52 s for five (tuned by hand, 47-48 s), 24 MB and 6-7 % of a core.
Among people, 32 starts: 155 of 160 goals (tuned 160), one run tipped over
and lost its five (tuned: 5 tipped over, and went on), 22 legs touched
against 24, 56.3 s against 58.8 s
([output](results/tb3_people_compare.txt); `tb3_brain.launch.py bare:=true`).

Only a differential drive with a 2D laser is found this way so far.

#### Told nothing of where it is

Nav2 waits for somebody to say where the robot is (`/initialpose`). With
`localise:=true` the Rust node finds out (`locate`, on unless
`locate:=false`): it looks for its scan over the whole map, every free place
and heading, and asks of each place found what the laser should have seen
from there. Only when one place is clearly better than all others does it
answer; otherwise it looks on as it moves, and given a goal meanwhile it
drives slowly to where there is room. `/initialpose` still sets it. In Nav2's
Gazebo world, with no initial pose, it reached 5 of 5 goals, twice.

Against AMCL after its own `/reinitialize_global_localization`, 24 starts a
map, the same for all: standing 3 s, once round on the spot, then driving
([output](results/locate_compare.txt), `scripts/ros2/locate_compare.py`;
a laser cast through the map with 1 cm of noise, no Gazebo, nobody about).
Right is within 0.5 m and 20 degrees:

| right, of 24 | after turning | after 5 m | after 10 m | wrong place given, after 10 m |
|---|---:|---:|---:|---:|
| `tb3_sandbox`, 3.5 m laser: this node | 7 | **24** | **24** | 0 |
| AMCL, Nav2's parameters | **19** | 22 | 23 | 1 |
| `depot`, 12 m laser: this node | 12 | **24** | **24** | 0 |
| AMCL, Nav2's parameters | 4 | 7 | 7 | 17 |
| AMCL, 20 000 particles | **17** | 18 | 20 | 4 |
| `warehouse`, 12 m laser: this node | **10** | **23** | **24** | 0 |
| AMCL, Nav2's parameters | 5 | 7 | 9 | 15 |
| AMCL, 20 000 particles | 7 | 9 | 14 | 10 |

Turning on the spot, AMCL is often the sooner: this node keeps quiet until it
is sure, and a laser that sees all round sees nothing new. AMCL always gives
some place, with a large covariance while it does not know.

Then picked up and set down elsewhere, the wheels feeling nothing: when the
scan has not fitted for 10 s the node looks over the whole map again, and
after another 10 m was right in 65 of 72, AMCL with Nav2's parameters in 11
of 72. In the 7 it believed a wrong place that looks much the same (4 of them
in the sandbox, whose walls are close to symmetric).
All of it measured a second time: 72 and 64 of 72, AMCL 37 and 11
([video of one try and of all 72](https://rsasaki0109.github.io/robot-navigation/located.mp4),
`scripts/locate_video.py`).

On more starts, cast the same way without ROS
(`ros2/brain_node/examples/locate_check.rs`), some with 5 or 8 people the map
does not know: 787 of 790 right, 3 never sure, none wrong; 222 before moving
at all. Known limits: given another building's map with a 3.5 m laser it can
believe a place that is not there, and in an earlier round of the comparison
it was wrong once at the start (1 of 72; it put itself right 10 s later).

#### Looking as far ahead as the plan

Where Nav2 reached all five goals it had been the quicker, 58 s against 78 s.
At the same speed the brain went further, to and fro. People were forecast
6 s ahead, but the planner looks further, and after the 6 s they walked
straight on, out through the walls: waiting for them to be gone looked good,
again and again. `nav_brain --horizon 20` (now the default of
`tb3_brain.launch.py`) forecasts 20 s, with people turning at walls all the
way. The same 16 starts:

| 16 starts each, 5 goals | goals really reached | pose ever > 0.35 m off | tipped over | legs touching (time) | median time, all runs | on the 9 starts Nav2 finishes |
|---|---:|---:|---:|---:|---:|---:|
| Nav2 (as it ships) | 59/80 | 8/16 | 0 | 29 of 76 (133.4 s) | 86 s | 58 s |
| this brain before | 80/80 | 2/16 | 2 | 19 of 80 (29.5 s) | 78 s | 73 s |
| `--horizon 20` | 80/80 | **0/16** | 0 | 11 of 80 (11.3 s) | 56 s | |
| and not standing by pillars | **80/80** | **0/16** | 0 | 15 of 80 (19.8 s) | **57 s** | 55 s |

Quicker than before (paired, p = 0.01); level with Nav2 where that finishes
(p = 0.86), and touching on fewer legs than Nav2 (p = 0.01), not surely
fewer than before (p = 0.6). Where people give way: 48-88 s, median 54 s in six
runs, one leg of 30 touched (1.1 s); Nav2 took 55 s. With no one 47-53 s, as
before; memory the same, but 71 MB on the 100 m map (67).

In the corridor the robot stood still beside a pillar for up to 618 s: with
no command better than standing it turned to where the plan is a second
later, past the corner, and stayed so. It now turns to where the plan
starts. Twelve runs each since: 60 of 60 goals and one tipped over with
either forecast, 92 s with 20 s and 116 s with 6 s; the person, who fills
the corridor, still touches it on 49 (48) of 60 legs, and it was lost in 2
(1) of the 12, and found itself.

#### Touching people less

Most of the people it still touched had come out from behind a pillar a
second or so before, and their track was new: it was used from its third
sighting (0.4 s), and its speed was then still half guessed. Others turned
back a little before or after where the forecast had them turn. Three
settings of `nav_brain`, now the defaults of `tb3_brain.launch.py`:
`--confirm 1` uses a track from its first sighting; `--det-sigma 0.03`
trusts a circle fitted to the laser to 3 cm, not 10, so that a new track
has its speed sooner; `--turn-spread 0.3` lets people turn 0.3 m sooner or
later than they usually do, each as likely.

Chosen in a light simulator without ROS, on 192 starts: 109 of 960 legs
touched against 164 (paired, p = 0.0008), 54 s a run against 57 s
(p = 0.002). In Gazebo, on the 16 starts above and 16 new ones:

| 32 starts, 5 goals each | goals really reached | pose ever > 0.35 m off | tipped over | legs touching (time) | median time, all runs | on the 19 starts Nav2 finishes |
|---|---:|---:|---:|---:|---:|---:|
| Nav2 (as it ships) | 120/160 | 16/32 | 0 | 55 of 156 (194.3 s) | 67 s | 59 s |
| this brain before | 160/160 | 2/32 | 2 | 36 of 160 (41.4 s) | 57 s | |
| with those three | **160/160** | **0/32** | 1 | 28 of 160 (21.8 s) | 58 s | 58 s |
| quicker planner (below) | **160/160** | 0/32 at the goals | 2 | 27 of 160 (25.5 s) | 58 s | |
| lighter ROS 2 node | **160/160** | 0/32 at the goals | 1 | 28 of 160 (23.5 s) | 58 s | |
| the same, run again beside the next | **160/160** | 0/32 at the goals | 2 | 26 of 160 (22.6 s) | 59 s | |
| **this brain now** (`--fit-gaps`) | **160/160** | 0/32 at the goals | 0 | **12 of 160 (8.8 s)** | **54 s** | |

Against Nav2 it touches on fewer legs (p = 0.004). Against before the gain
is not certain in Gazebo (p = 0.37 for legs, 0.11 for seconds): 15 to 8
legs on the first 16 starts, 21 to 20 on the new ones. Where people give
way: 50, 57 and 69 s, no one touched; with no one 47-48 s; in the corridor
48 of 60 legs, as before, 60 of 60 goals, 91 s, 2 of 12 tipped over, 1
lost.

**Where someone half in sight is.** What was left was mostly the velocity of
someone who has just come out from behind a pillar, wrong for most of a
second: told that right, the light simulator's robot touched someone on 9 of
160 legs, not 33. The circle was fitted to the points in sight alone, so
someone half out was put where that half was, and as more of them came out
their speed was taken for low. `--fit-gaps`, now a default, also keeps the
circle out of the beams that went by. On recorded scans 32 % of people are
untracked or over 0.4 m/s wrong at their second scan, not 64 %. In the light
simulator, on 384 new starts, 135 of 1920 legs touched against 233
(p < 0.001), 53 s against 56 s (p = 0.013); in Gazebo, 32 starts in turn, 12
of 160 against 26 (p = 0.02) and quicker (p = 0.02). With people who give way
or no one, none touched, as before; in the corridor no difference (24 runs
each: 96 and 97 of 120 legs, p = 1.0; time p = 0.85). The people there are
round, as the fit takes them to be; for people on two legs, see next.

**People on two legs.** A laser as low as the TurtleBot3's meets shins, not
bodies, and two legs were often taken for two people. `--find-shins`, now a
default, takes legs in pairs for one person, and finds out by itself, from
the width of what it sees whole, whether it meets legs or bodies. In Gazebo
with people on two legs (`TB3_SHINS=1`), 32 starts in turn:

| people on two legs, 32 starts, 5 goals each | goals really reached | tipped over | legs touching (time) | median time |
|---|---:|---:|---:|---:|
| Nav2 (as it ships) | 135/160 | 4 | 55 of 160 (274.3 s) | 62 s |
| this brain without | 158/160 | 5 | 51 of 160 (45.5 s) | 69 s |
| with `--find-shins` | 159/160 | 3 | 24 of 160 (19.4 s) | 55 s |
| **this brain now** (tracks held further) | 157/160 | 2 | **22 of 160 (22.6 s)** | **56 s** |

With `--find-shins`, fewer legs touched for sure (p = 0.002); the mean time,
64 s against 83 s, is not (p = 0.37: a few long runs make most of it). In the light simulator,
on 192 starts, 147 of 960 against 337 (p < 0.001) and 55 s against 62 s
(p < 0.001); with round people no difference (80 and 82). People on two legs
are still touched more often than round ones. The legs are a simple model of
walking, not recorded people.

When someone's second leg comes into view, where they seem to be jumps, and
the tracker at times took them for someone new. It now holds on to a track up
to 0.8 m off, not 0.5 m (`--gate 0.8`), and both legs side by side are no
longer taken for a round body. In the light simulator, on 384 new starts,
249 of 1920 legs touched against 307 (p = 0.004), in the same 54 s; round
people no more often (95 and 107 of 1280, p = 0.37). In Gazebo, 32 starts in
turn with the brain before it, no difference: 22 of 160 against 23 (p = 1.0),
157 goals against 156. Its three goals missed are one run, tipped over.
Round people were not run again in Gazebo.

Nav2 was run on the same starts, but not in turn. Against it, this brain now:
fewer legs touched (p = 0.003), more goals really reached (p = 0.02), and the
time not surely shorter (means 79 s and 113 s, p = 0.37). Where Nav2 did reach
every goal, 23 of the 32 starts, it took 59 s and this brain 56 s. Nav2 said
it had arrived at 141 goals; at 6 of those it was over 0.35 m off. All of
navigation and localisation held 221-243 MB with Nav2, 22-50 MB with this
brain.

**The same for less processor time.** That cost processor time, so the
planner now drops a move that cannot better what it has before working out
the risk of it, and works out where people are at a time once. On 1765
recorded frames, with no limit on time, every reply is the same, for half
of the processor time (12.6 to 6.2 % of a core). On its own that was no
gain: with the same 200 ms a plan the light simulator's robot touched
people on 457 of 3360 legs against 406 (p = 0.04; why is not known). With
100 ms (`--plan-budget-ms 100`, now the default) it is 349 of 2880 against
350, and in Gazebo 27 of 160 against 28. All of navigation and
localisation takes 14-22 % of a core with people about, median 17, against
21-23 % before on the same machine
([output](results/tb3_memory.txt)).

The ROS 2 node then went from 7.1 to 5.4 % (medians of the 32 starts), and
all together from 16.7 to 15.4, with the same answers to the last bit
(4800 scans fitted, 40000 commands chosen): what comes hundreds of times a
second has a ROS node of its own, so that looking for it does not look at
every service and action too, and the searches give up on what can no
longer win. Touched: 28 of 160 legs against 27 (p = 1.0). Nearly half of what the
node still takes is receiving messages, most of them the simulator's
`/clock` and the IMU.

What is left is mostly people the laser has only just seen, five times a
second. Slowing by blind corners, keeping further off, replanning more
often and guessing where hidden people walk on to did not help
([all of it](results/tb3_people_compare.txt)).

Learning whether people give way from watching them (`nav_brain
--learn-give-way --give-way-memory FILE`, new: did a person with the
robot in front stand, or walk on past it; kept from run to run) learnt
it among people who do (in the second run: they stand within ~0.7-0.9 m,
22 times stood, none walked on) and nothing among people who do not (3
against 20). Planning on what it learnt was not measurably faster in
three runs (74 s a run against 77 s; told their rule, 58 s): the runs
spread from 49 s to 107 s. It stays off by default.
The spread is detours: on the first leg the robot either crosses in
front of a person ~1 s off or backs off and waits, and later people who
stand for it close its way, and it goes the long way round while they
wait for it (`results/tb3_people_compare.txt`; `BRAIN_FRAMES=FILE`
records what `brain_node.py` sends the brain, to replay it).
Among people who
give way (`--give-way 0.8`: they stand while the robot is close in front
of them) Nav2 took 55.8 s with no contact, the brain 83.9 s with 2 of 15
legs touching: it plans as if they would not stand. Told how they give
way (`nav_brain --give-way 0.8`, new: people stand while its last plan
has it close in front of them), it took 63.1 s, 1 leg touching (0.3 s);
with Nav2's robot radius as well (`--radius 0.22`: at 0.25 the way out
of two corners along the wall was closed, and it went round among the
pillars) 56.0 s (48.8-64.6), level with Nav2's 55.8 s, but with 1 leg
touching (0.7 s) and passing nearer the walls (centre 0.12-0.15 m from a
wall cell against Nav2's 0.24 m).
What the dumps (`TB3_DUMP=1`) show:
- **The first contact is a person not yet seen.** In each brain run it
  comes at ~9.6 s where the robot's way crosses a lane: the person was
  behind a pillar until 1.4 m away, walking at 0.8 m/s against the
  robot's 0.5 m/s, and a turning differential drive did not get out of
  the way. Replayed with the people's true positions instead of tracks,
  the brain backs off from 6.8 s on; on its tracks it kept going. Where
  and why Nav2 avoided this is not checked (its paths and timing differ).
- **A contact breaks the localisation, and with it the rest.** The
  people are moved by Gazebo's `set_pose`, so walking into the robot
  shoves it; AMCL loses the pose and from then on 40-57 % of the laser's
  returns are neither the map's walls nor people (Nav2's dumped runs:
  under 1 %). The walls become people (5-6 phantom tracks a frame against 3
  people), nearly every plan is over the risk threshold (`plan_risk`,
  new: 115 of 125), and the least-risk fallback drives through real
  people as well as phantoms.
- **Nav2's collision monitor does not help the brain.** Its "approach"
  zone stops every motion once anything is inside the footprint,
  backing away too; the brain passes things closer than Nav2, and it
  froze for good 0.13-0.2 m from a wall, and in a person's lane. The
  launch file can add it (`collision_monitor:=true`) and leaves it off.

`--velocity-sigma M/S` (new: a track whose velocity is uncertain, as one
just seen again from behind a pillar, is forecast to spread that fast)
and planning for the turn (`--limits`) did not change this. Nor, in the
end, did seeing round corners: `--blind-speed M/S` (new) takes each edge
of what the laser cannot see, deep enough to hide a person, as someone
who may be there (`--blind-p`) walking out at M/S. At 0.8 m/s and p 0.5
the first contact came 30 s later (39-40 s instead of 9.4-9.7 s), but
the robot went to and fro by its start meanwhile and was then caught up
from behind by a person walking faster than it drives; at p 0.2 it met
the hidden person at 9.2 s as before. Nor did finding the robot again
on the map after a shove (`brain_node` `relocalise:=true`, new, off by
default): the scan's best pose said the robot stood still for 11 s while
held, its wheels turning and the odometry's heading coming round 180
degrees, and a fix handed to AMCL lasted a fraction of a second (four
versions, all slower than without; `results/tb3_people_compare.txt`).
Heading from the IMU (`tb3_brain.launch.py imu:=true`, new: an EKF from
the wheels' speed and the IMU's turn rate; the TB3's SDF leaves its IMU
unjoined, reading no turn, which the launch fixes) mostly brought the
localisation back after a contact (23 % of returns off the map, against
40-57 %), but not the result: 105.7 s and 12 of 15 legs touching, still
with the hidden person at 9.2-9.5 s (by AMCL's pose). Walking hidden
people out only along open corridors (`--blind-run 1.0`) and standing
when the wheels slip while the scan does not move (`slip_check:=true`)
did not either. Not shown: the
brain against Nav2 among people who make room, as on THÖR and CrowdBot.

Slowing down near what the laser cannot see instead (`--blind-slow`, new,
off by default) came from the web demo's blind doorways, where it kept
0.30 to 0.68 m from people stepping out, against 0.14 to 0.19 m not
slowing; round blind corners it bought nothing but time, so the demo
does not slow there. The brain finds openings: seen floor next to unseen
floor, not across a wall, with room behind to hide a person, within
`--blind-range`; ahead of it (passed by no more than 0.5 m on the way to
the goal) it plans at 0.35 m/s within 1 m of the nearest, 0.35 m/s more
each metre further, and says so in `blind_cap`. Driven along a 1.4 m
corridor with doorways on both sides it slows to 0.35 m/s at each and is
back to full speed 1 m past the last; in an open room it does not slow;
passing a 0.8 m pillar 1 m off its way it slows to 0.5 m/s
(`scripts/blind_slow_check.py`). Among the TurtleBot3 sandbox's walking
people (three runs, with three runs of the defaults alongside) it reached
every goal but touched people as often (10 legs of 15 either way) and was
no faster; it stays off by default (`results/tb3_people_compare.txt`). Nor does
`--restart 4` (someone who has just stopped may set off again) surely keep it
off people here, as it did on the live demo's stairs: among people who rest
at the end of their lane 277 of 1920 legs touched someone, 292 without.
Guessing how someone who has just come into sight walks from the ways people have
walked there, and remembering who went out of sight (`--learn-ways 3
--remember 4`), did not help surely (213 of 1920 legs, 220 without) and was
5 % slower; both stay off.
A quicker laser, 10 scans a second for 5, helped in the light simulator (189
of 1920 legs, 244 without) but not over 32 starts in Gazebo (20 of 160 legs,
15 of 157 without), so we do not say it does.

#### Through ROS 2 on THÖR's crossings

In the simulator and on the crossings real Nav2 drove, on the 197 that do
not start in contact ([output](results/thor_crossing_16_ros2_brain.txt)):

| through ROS 2 | base | collisions (95 % CI) | reached | mean time |
|---|---|---:|---:|---:|
| real Nav2, DWB | differential drive | 27.4 % (21.7-34.0) | 97 % | 10.3 s |
| this brain, following the plan where it is | differential drive | 18.3 % (13.5-24.3) | 100 % | 8.9 s |
| **this brain**, turning ahead (defaults) | differential drive | **13.7 %** (9.6-19.2) | 100 % | 8.8 s |
| **this brain** | holonomic | **5.6 %** (3.1-9.7) | 100 % | 8.2 s |
| **this brain**, through the Go2's own interface | holonomic | **3.6 %** (1.7-7.2) | 100 % | 8.3 s |
| **this brain**, `go2.launch.py`, lidar as a point cloud | holonomic | **4.6 %** (2.4-8.5) | 100 % | 8.5 s |
| **this brain**, the same, on its own SLAM map of the empty room | holonomic | **6.1 %** (3.5-10.3) | 100 % | 8.5 s |
| (the same brain moving as its plan, no ROS) | point | 1.5 % (0.5-4.4) | 100 % | 7.9 s |

Paired, on the same differential drive, only Nav2 collided in 38 and only
this brain in 11 (p = 1e-4); on a base that can also step sideways, only
Nav2 in 47 and only this brain in 4 (p = 2e-10). Most of what this brain
loses against moving as its plan is the differential drive: it has to
turn before it can dodge (on the same crossings, only the differential
drive collided in 26, only the holonomic base in 1, p = 4e-7). Turning
ahead helps a little: a differential drive that waits turns to face where
the plan goes next (`pre_turn`), and one that moves steers for where the
plan will be 0.5 s later (`lookahead_s`), not where it is now; 18.3 % goes
to 14.7 % and then 13.7 % (only the first collided in 17, only the last in
8, p = 0.11; these two runs also had `NAV2_WATCH=1`, which on its own
changes nothing), still against 5.6 % sideways (21 against 5, p = 0.002).
Planning for the turn (`--limits 1,0,0,1.5`) changes nothing
(18.3 % against 19.8 % without, p = 0.68). Neither does letting it watch
the people for the second before it sets off (`NAV2_WATCH=1`), and the
brain answers a scan within one simulator step (0.05 s), so latency is not
it either. This is still the simulator, not a robot: the node has not
driven real hardware.

#### On a Go2's own interface

A Unitree Go2 does not take `/cmd_vel`. Its ROS 2 interface
([unitree_ros2](https://github.com/unitreerobotics/unitree_ros2)) takes
sport API requests on `/api/sport/request` and reports
`unitree_go/SportModeState` on `sportmodestate`.
`scripts/ros2/go2_sport_bridge.py` translates both ways:
- each `/cmd_vel` becomes a `Move` request (API 1008, parameter
  `{"x": vx, "y": vy, "z": yaw rate}`, as Unitree's own `SportClient`
  builds it), with `StopMove` (1003) when commands stop for 0.5 s;
- the state becomes `/odom` and TF `odom` → `base_link`.

With `NAV2_UNITREE=1` the simulator speaks that interface instead of
`/cmd_vel` and `/odom`. Brain, bridge and simulator then ran the 197
crossings ([outcomes](results/thor_crossing_16_ros2_brain_go2_sport.jsonl)):
3.6 % collisions, no worse than the holonomic base driven directly
(5.6 %; 7 against 3, p = 0.34), against Nav2 DWB 50 against 3
(p = 6e-12).

`scripts/ros2/go2.launch.py` starts everything between a Go2 and a goal:
- `pointcloud_to_laserscan`: the lidar's cloud (`utlidar/cloud`) to `/scan`;
- slam_toolbox: `/map` and `map` → `odom` (or, given a map, localisation
  on it, with map_server serving the map);
- the bridge and the brain.

```bash
cargo build --release --example nav_brain --features navigation,perception
ros2 launch scripts/ros2/go2.launch.py
ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped \
    "{header: {frame_id: map}, pose: {position: {x: 3.0, y: 0.0}}}"
```

With the simulator's lidar as a point cloud (`NAV2_CLOUD=1`) and its map
given (`slam:=false`), the whole launch ran the 197 crossings
([outcomes](results/thor_crossing_16_ros2_brain_go2_launch.jsonl)):
4.6 %, the same as the bridge alone (2 against 4, p = 0.69), and against
Nav2 DWB 49 against 4 (p = 7e-11).

The brain can also take the cloud itself instead of the scan
(`points:=true`). `brain_node.py` moves each cloud into `base_link`, cuts
it to -0.2..1.4 m and thins it to 5 cm, and `nav_brain` finds people as
clusters of points standing up, as on CrowdBot's lidar. On the simulator's
lidar with people and walls 1.2 m tall (`NAV2_CLOUD=3d`), the 197 crossings
had 3.6 % collisions on the cloud
([outcomes](results/thor_crossing_16_ros2_brain_go2_points.jsonl)) and
3.0 % on the scan made from it
([outcomes](results/thor_crossing_16_ros2_brain_go2_scan3d.jsonl); 0
against 1, p = 1). Against Nav2 DWB, that is 2 against 49 (p = 1e-12) on
the cloud. In a crowd, add `--gate 0.5 --accel 0.3 --confirm 3` to
`brain_args`.

#### Stairs, with the ROS 2 node

Give `nav_brain` the height of the ground and it plans up and down it, and
finds people on it, in the same clouds:

```bash
brain_node --ros-args -p points:=true -p cloud:=livox/points \
  -p cloud_min_z:=-1.6 -p cloud_max_z:=3.2 -p holonomic:=true \
  -p brain_args:="--ground heights.txt --radius 0.3 --restart 4"
```

The robot makes `heights.txt` itself, driven round by hand once, up and down
the stairs too, with its place on the map known as ever:

```bash
brain_node --ros-args -p points:=true -p cloud:=livox/points \
  -p cloud_min_z:=-1.6 -p cloud_max_z:=3.2 -r cmd_vel:=not_used \
  -p brain_args:="--survey heights.txt --lidar 0.161,0,0.123"
```

(`cmd_vel` is put aside so that the node does not hold the robot still while
you drive; `--lidar` is where the lidar is on the body.) How high the body is
it works out from the ground so far, and from the body's lean where that is
out of sight. People walking by are left out; someone who stands there the
whole time is not. What was not seen is as good as a wall, but for gaps up to
0.4 m across, which take after what is round them: look the file over where
there is a drop.
Up to the loft on files made like this, one drive of 100 s each: 100 of 100
starts, touching someone in 3, against 4 on the exact heights; on drives of
60 s with half the points also 100 of 100, touching someone in 2
([every run](results/stairs_mid360_ros2.txt)). It takes a third of one core
and 84 MB while you drive.

It can find its own place as well, by the walls in the same clouds, with only
an odometry that drifts: add `--place` to `brain_args` and
`-p localise:=true`, for the drive and after it, and `--lidar` there too.

```bash
brain_node --ros-args -p points:=true -p cloud:=livox/points \
  -p cloud_min_z:=-1.6 -p cloud_max_z:=3.2 -p holonomic:=true \
  -p localise:=true \
  -p brain_args:="--ground heights.txt --place --lidar 0.161,0,0.123 --radius 0.3 --restart 4"
```

Tell it on `/initialpose` about where it starts. In simulation it was 1 cm off
(5.5 cm at most) with an odometry that drifts by some 3 % of the way, and got
up in 100 of 100 starts, touching someone in 7; told its place exactly on the
same files, in 3, which 100 starts do not tell from chance. On the odometry
alone it got up in 11 of 33. With three times the drift the map came out bent
by up to some 20 cm, and it still got up in 100 of 100. It closes no loops.

On a finished `heights.txt` it notices when it is lost (carried, or its feet
slipped): what it sees hangs in what should be empty air, or lies behind
walls. It stops then and looks for itself all over the map. Where places look
alike it keeps them all in mind and walks to where they do not, at up to
0.6 m/s, among people as ever, if possible where it can walk in all of them;
once it is clear it goes on to its goal. After 30 s without that it gives the
goal up. So **it walks while it does not know for sure where it is**, but only
with a goal, and only on ground it has mapped. Thrown off by 0.5 to 4 m on the
way it got there in 130 of 132 climbs in four buildings, 33 each, on starts
that had no part in making it
([every run](results/stairs_mid360_ros2.txt)).

It notices while it makes the map, too, and leaves the map as it is until it
is back. It can only find itself where it has been, so when the node warns
`lost`, drive back the way you came until it says `back on the map`. In
simulation, thrown off four times in each of three drives, it was back all 12
times and got up in 100 of 100 starts on those maps, touching someone in 9;
on maps made without this, in 0 of 33.

All that was in one room with a loft. In three other buildings, each on the
map it made there itself, one drive each, 33 starts a row
(`STAIRS_WORLD=office`, `hall`, `house`):

| | got there | touched someone | thrown off on the way: got there | touched someone |
|---|---:|---:|---:|---:|
| office: a corridor of eight rooms much alike | 33 of 33 | 2 | 33 of 33 | 5 |
| hall, 28 by 18 m | 33 of 33 | 3 | 33 of 33 | 1 |
| house: small rooms, doors of 0.9 m | 32 of 33 | 0 | 31 of 33 | 2 |

- **Rooms that look alike.** Before it went to look, it gave up in 32 of 33
  in the office. Now its place was right again after 0.8 s (median), but in
  three climbs only after 10 to 17 s and 4 to 12 m of walking
  ([video](https://rsasaki0109.github.io/robot-navigation/lost.mp4)).
- **Thrown off while it makes the map**, it was back after 103 of 115 leaps
  in 24 replayed drives, but 5 of the 24 maps were spoilt, 4 of them in the
  hall: at the edge of what it has seen a leap can go unnoticed. Without
  leaps there was no false alarm.
- **Not every drive made a map that will do.** Of six through these
  buildings without leaps, three did their job; people blocked two for good,
  and on one map of the house it found no way through the doors. Look the
  file over, and drive again.

**Holes that are not on the map.** A cover left open, a stair head that was
not there when the map was made: where the lidar sees under the floor of
`heights.txt`, the robot keeps off, goes round if it can and stops if it
cannot, and the node warns `no floor at X, Y`. In simulation, a hole of 0.6 to
1.6 m a side somewhere on the way in each climb, on starts that
had no part in making it ([every run](results/stairs_mid360_ros2.txt),
[video](https://rsasaki0109.github.io/robot-navigation/hole.mp4)):

| | before: fell in | keeps off: fell in | with `--nod`: fell in | got there | touched someone, without and with `--nod` |
|---|---:|---:|---:|---:|---:|
| a hole with a way round | 12 of 44 | 4 of 100 | **0 of 100** | 96 | 3 and 8 of 100 |
| a trench from wall to wall | 40 of 44 | 5 of 100 | **0 of 100** | none can | 21 and 24 of 100 |
| no hole | | | | 199 of 200 | 6 and 11 of 200 |

- **It puts its nose down to look.** The Mid-360 on its back sees no floor
  nearer than some 1.3 m ahead, and while it climbs, nose up, none of the floor
  above: most falls were just over the head of the stairs. With `--nod 0.35`
  in `brain_args` it stops where it would step on floor it has not seen, and
  the node asks on `body_pose` (`geometry_msgs/Pose`) for a body 0.35 rad nose
  down, for 1.2 s at most, and goes slowly onto what it still has not seen; but
  where someone would walk into it so, it gets out of their way first. Your
  robot has to do as `body_pose` says; `go2_sport_bridge.py` hands it to a Go2,
  not tried on one.
- **The price of looking: it may touch more people.** With no hole on 11 of 200
  climbs, on 6 without `--nod`: that can be chance, as can the other rows.
  Before it put getting out of the way first it was 12 and 3 of 100, on other
  starts. It takes 1.2 s longer (median). It is off unless you ask for it.
- **It can still fall in**: none in these 200 is not never. On 12 starts picked
  because it had fallen in there without `--nod`, each run three times, it fell
  in once. Beside and behind it sees no floor at all. This is no cliff sensor;
  a robot that can fall needs one as well.
- **A hole shorter than some 0.3 to 0.45 m along its view it cannot tell**
  from floor. Smaller ones were not tried.
- **Without a hole** it warned of one that was not there in 1 of 200 climbs,
  and got there all the same; without `--nod` too.
- These numbers replace those of earlier versions; the results file keeps
  their totals. The version was fixed before these starts were run.
- It keeps a hole in mind until it sees floor there. Once it is filled in, and
  the robot cannot look at it, start the node anew.

The file is a grid in the map's frame: `# origin: X Y`, then, if you like,
`# unseen: H` (cells of that height were never seen: a wall to plan round, but
nothing to tell by whether it is lost), then `nx ny cell`, then `ny` rows of
heights in metres, southernmost first, walls and rails as high as they are;
one height a place, no floor above another. TF needs the
lidar's place on the body and the body's lean (map to `base_link` with roll
and pitch): the node holds each cloud level by it. `cloud` has to be a
`PointCloud2` (not Livox's own message). On exact heights, in simulation, with
a Mid-360 nose down by 13 degrees, it got up to the loft in 100 of 100 starts
and touched someone in 4; on a base that cannot step sideways in 20 of 20,
touching someone in 5 ([every run](results/stairs_mid360_ros2.txt)). All
20,000 points of a cloud cost 42 % of one core and 54 MB, a fifth of them 15 %
and 46 MB. It has not been on a real robot.

Scored against the simulator's true people (`/sim/people`; the brain
publishes its tracks on `/people`), within 7 m, over 12 crossings:

| the brain gets | tracks a frame | recall | precision |
|---|---:|---:|---:|
| the scan, with the latest pose | 14.3 | 97.1 % | 46.8 % |
| the scan, with the pose at the scan's time | 7.5 | 97.5 % | 79.7 % |
| the cloud, with the pose at the cloud's time | 5.0 | 92.4 % | 88.8 % |

- **The scan arrives late.** `pointcloud_to_laserscan` waits for the
  cloud's transform before it publishes, so the scan reaches the brain
  after the robot has moved on. `brain_node.py` used to place it at the
  robot's latest pose. Turning, that put the walls a few tenths of a metre
  off the map: 77 % of the false tracks were within 0.6 m of a wall.
- **Now it takes the pose at the scan's time.** Each scan and each cloud is
  placed where the robot was when it was taken (TF at the message's stamp,
  else the latest). False tracks on the scan fell from 7.4 to 1.1 a
  frame, and
  collisions from 4.6 to 3.0 % on the scan and from 5.1 to 3.6 % on the
  cloud. Neither change is significant (p = 0.45 both). The two rows above
  are rerun with this; the other ROS 2 rows are from before it.
- **The cloud misses some people the scan finds.** Run offline without ROS,
  the cloud's detector misses 4 % of people. Of those, 44 % are hit by
  fewer than 4 of its beams and 52 % stand within 0.8 m of someone else.
  The scan, offline the same way, misses 2 %.

With SLAM mapping as it goes (`NAV2_NO_MAP=1`), the robot set off and then
stopped: people who stand still for a while are mapped as walls, and among
them there was no plan. So, as with Nav2, map the place first while it is
empty, then localise on that map:
- `NAV2_MAP_OUT=PATH` walks the empty room through the crossings' starts
  and goals and saves slam_toolbox's pose graph (`PATH`) and its map
  (`PATH.yaml`);
- `slam_mode:=localization map_file:=PATH map:=PATH.yaml`: slam_toolbox
  localises on the pose graph and map_server serves the empty map on
  `/map`. slam_toolbox's own map, built from recent scans with the people
  in it, goes to `/slam_map`.

With nothing given but the lidar's cloud and the Go2's state, the 197
crossings ([outcomes](results/thor_crossing_16_ros2_brain_go2_localize.jsonl))
had 6.1 % collisions, against 4.6 % with the map given (5 against 8,
p = 0.58) and Nav2 DWB 46 against 4 (p = 4e-10). Localisation was not the
cost: within 2 cm and 0.4°, and on the simulator's own map it gave 5.6 %.
The map's cells were. Planned on the SLAM map's own 0.05 m cells the brain
collided 21.3 %, and on 0.2 m cells 12.2 % (18 against 6 at 0.4 m,
p = 0.02): the space-time search has more cells to cover and answers
later. So `nav_brain` plans in cells of about `--cell` (0.4 m).

The community [go2_ros2_sdk](https://github.com/abizovnuralem/go2_ros2_sdk)
already publishes `/scan`, runs slam_toolbox and takes `/cmd_vel`. There,
launch it with `nav2:=false` and run `brain_node.py` in Nav2's place, with
no bridge. Caveats:
- The messages were built here from Unitree's definitions, not taken from
  a Go2.
- The simulated Go2 is the kinematic base above, not legs; legs cost
  collisions (see the next section).
- Nothing here has walked a real Go2.

#### Its eyes on real lidar, in a real crowd

Everything above sees simulated people. [CrowdBot_v2](https://doi.org/10.5281/zenodo.17694140)
(CC BY 4.0) has real ones: the Qolo robot driving through Lausanne's
Christmas market with two Velodyne VLP-16s, and pedestrian tracks from a 3D
detector (Person-MinkUNet with DR-SPAAM, AB3DMOT). Those tracks are the
reference here: a strong detector's output, not hand labels.

`scripts/crowdbot_perception.py` gives `nav_brain` the robot's pose, a map
of what does not move, and either:
- **a 2D scan**, as `go2.launch.py` makes one: the cloud cut to a height
  band and binned to 360 beams out to 8 m, as `pointcloud_to_laserscan`
  does; or
- **the cloud's points** in a band from the legs to the chest (`"points"`,
  `--points`). They are clustered from above, and a cluster counts as a
  person when it is up to 1.2 m across and at least 0.6 m tall.

The map is made from the sequence: cells the scan hit in most of the frames
that reached them. The brain's tracks are scored against the reference's:
- recall: reference people with a track within 0.5 m;
- precision: tracks with a reference person within 0.5 m;
- how far off the velocity is;
- where a found person is 1 s later.

<p align="center"><img src="docs/media/crowdbot_perception.gif" width="480" alt="Real lidar in a crowd: reference people, the brain's tracks from the cloud's points and their velocities"></p>

On two sequences from 2021-12-03, 19-27-16 (68 s) and 19-29-35 (88 s),
within 7 m of the robot: 25.9 and 21.8 reference people a frame
([output](results/crowdbot_perception.txt)). Each cell gives the two
sequences.

| | 2D scan | the points | the points, tracker for crowds |
|---|---:|---:|---:|
| recall | 40 / 18 % | 50 / 33 % | **52 / 34 %** |
| precision | 26 / 20 % | 40 / 38 % | **42 / 42 %** |
| velocity error of people walking, median | 0.33 / 0.37 m/s | 0.20 / 0.23 m/s | **0.17 / 0.20 m/s** |
| the same, 90th percentile | 1.60 / 1.72 m/s | 1.02 / 1.59 m/s | **0.46 / 0.51 m/s** |
| where they are 1 s later, median | 0.48 / 0.51 m | 0.32 / 0.34 m | **0.28 / 0.29 m** |
| the same, 90th percentile | 2.27 / 1.96 m | 1.37 / 1.68 m | **0.67 / 0.75 m** |
| (standing still instead, median) | 0.46 / 0.59 m | 0.37 / 0.40 m | 0.36 / 0.40 m |

"Tracker for crowds" is `--gate 0.5 --accel 0.3 --confirm 3`: a track and a
detection more than 0.5 m apart are never paired; people's velocity changes
more slowly; a track needs three detections.

What this says:
- **A 2D scan at leg height misses most of a dense crowd.** Only 20–42 % of
  the people the 3D detector finds end a beam of it; the rest are behind
  others.
- **The cloud's points see past them.** The lidar's other rings go between
  and over shoulders, and the clusters' height leaves out bags and what lies
  on stalls. Recall rises by almost a third on the first sequence and nearly
  doubles on the second, and precision rises with it.
- **The 2D scan's tracks jump between people.** Their velocities are off by
  1.6 m/s at the 90th percentile, so the 1 s forecast is hardly better than
  standing still on the median, and far worse at the tail. There are two remedies:
  - Forecast such tracks standing still: `--max-person-speed 1.5` (0.40 /
    0.43 m on the 2D scan).
  - Keep tracks from jumping in the first place: the tracker for crowds.
    Then the velocity's tail shrinks threefold and the forecast beats
    standing still by a quarter.
- **The reference's own forecast is still twice as good** (0.13 m). That is
  how far a learned detector and its tracker still are ahead. Both of this
  brain's settings for real lidar are off by default, since simulated
  tracks are not this noisy.

**The same lidar through ROS 2.** `scripts/ros2/crowdbot_replay.py`
replays a sequence in real time as a Go2 would give it: the cloud on
`utlidar/cloud`, Qolo's pose on `sportmodestate`, the static map on `/map`,
and the recording's time on `/clock`. `go2.launch.py` runs on it unchanged
(`points:=true`, with the crowd's tracker settings). The replay scores
`/people` as the direct run is scored
([output](results/crowdbot_ros2_replay.txt)):

| sequence | recall, ROS 2 | direct | precision, ROS 2 | direct |
|---|---:|---:|---:|---:|
| 19-27-16 | 49.5 % | 51.6 % | 43.4 % | 42.3 % |
| 19-29-35 | 33.4 % | 34.4 % | 42.5 % | 42.2 % |

The brain answered 83-84 % of the frames in real time; it skips to the
latest cloud when it falls behind. Through ROS 2, the brain finds about as
many people as it does run directly.

**Planning on that lidar through ROS 2** (`crowdbot_replay.py --goals`,
[output](results/crowdbot_ros2_plans.txt)). Every 2 s the replay sends a
goal on `/goal_pose`: where Qolo was 10 m further on, as in the crossings
below. The robot cannot leave Qolo's path, because the lidar was only
there. So each plan the brain publishes (3 s ahead) is scored, not driven:
does it come within 0.5 m of a reference person where they really were?
It is compared with a straight line to the goal at 1 m/s, and with Qolo's
own path. The replay ran at half speed, so the brain kept up. Over both
sequences (362 plans):

| path | within 0.5 m of someone in 1 s | in 3 s |
|---|---:|---:|
| the brain's plan, constant velocity forecast | 5.0 % | **22.7 %** |
| the brain's plan, people standing still | 5.3 % | 25.6 % |
| a straight line to the goal | 3.3 % | 30.1 % |
| Qolo, as driven | 0.6 % | 1.9 % |

- **Planning on the real lidar avoids people the straight line meets.**
  Over 3 s, paired on the same plans, only the plan conflicted in 16 and
  only the line in 43 (p = 0.0006).
- **The forecast does not help yet.** Against people standing still: 8
  against 14 (p = 0.29). The tracker finds about 40 % of the people; see
  below for whether that is why.
- **In the first second the plan is no better than the line** (12 against
  6, p = 0.24); see below.
- **People made room for Qolo, not for the plan.** As in the crossings
  replayed as recorded, a plan off Qolo's path meets people who never saw
  it. Qolo's 1.9 % is the floor of that.
- **In real time**, the brain answered 77-89 % of the frames, and its plans
  conflicted in 3 s about as often (20.8 %).
- **The fix for empty plans.** First, one plan in five came back empty
  (32 of 163 on 19-27-16). The planner grows the walls by the robot's
  radius and half a 0.4 m cell's diagonal, about 0.6 m. That closed the
  passages between stalls that Qolo drove through: 26 of the 32 had the
  start or the goal in a closed cell. `nav_brain` now moves a closed start
  or goal to the nearest open cell within 1 m, which left 10 empty plans,
  all of them out of search budget. Its reply now says why a plan failed
  (`plan_error`), and `brain_node.py` logs it.

**Perception or forecast?** (`scripts/crowdbot_plans.py`,
[output](results/crowdbot_plans.txt)). The same scoring offline, without
ROS, where the brain can plan around the reference people (`"people"` in
its frame, velocity over their last 0.5 s) instead of its own tracks.
Both sequences, about 365 plans each:

| the brain plans around | forecast | within 1 s | within 3 s |
|---|---|---:|---:|
| its own tracks | standing still | 6.6 % | 25.1 % |
| its own tracks | constant velocity | 5.7 % | 24.9 % |
| the reference people | constant velocity | **3.5 %** | **22.0 %** |
| the reference people | standing still | 4.6 % | 24.6 % |
| (a straight line to the goal) | | 3.0 % | 31-32 % |
| (Qolo, as driven) | | 0.8 % | 2.2 % |

- **Neither better perception nor the forecast makes a significant
  difference here.** Even around the reference people, the forecast beats people
  standing still only 10 against 19 (p = 0.14). The reference people
  instead of the brain's own tracks: 19 against 27 (p = 0.30). Every
  planner beats the straight line over 3 s (p < 0.003), and none comes
  near Qolo.
- **The first second is mostly people the brain did not see.** Of the 21
  plans that came within 0.5 m of someone within 1 s, the brain was
  tracking that person in 6. Around the reference people, the plan is
  as good as the line in the first second (9 against 7). Around its own
  tracks it is worse (14 against 4, p = 0.03). The tracks alone, own
  against reference, differ 8 against 2 (p = 0.11).
- **The rest is the replay itself.** People made room for Qolo, and a
  plan off its path meets people who never saw it
  (Qolo's 2.2 % against 22 % for the best plan). A replay cannot say more;
  people who react, as in the crossings below, can.
- **A bigger search budget gives plans no safer.** `nav_brain
  --expansions 200000` (60000 by default) finds the 10 plans that ran out
  of budget. Each takes 1.2-1.9 s, and 3 of them come within 0.5 m of
  someone within 1 s; all other plans are the same. Planning takes 73 ms
  in the median, but 11 % of the plans take longer than the 0.4 s between
  them. That is why the brain falls behind in real time.

**Finding more of the people** ([output](results/crowdbot_detect_split.txt)).
The point detector joins points within 0.3 m of each other and drops a
group wider than 1.2 m. In this crowd, people standing close make one such
group, and all of them were dropped. With `--split`, such a group is joined
again at half the distance, down to 0.075 m, and its parts are judged
again. `--person-points 20` (10 by default) keeps out the small pieces
this makes. With the crowd's tracker settings, on the real lidar:

| detector | recall, 19-27-16 | precision | recall, 19-29-35 | precision |
|---|---:|---:|---:|---:|
| as before | 51.6 % | 42.3 % | 34.4 % | 42.2 % |
| `--split` | 74.4 % | 35.9 % | 71.5 % | 35.7 % |
| `--split --person-points 20` | **69.1 %** | **42.3 %** | **67.3 %** | **42.5 %** |
| `--person-points 5` (no split) | 53.9 % | 39.6 % | 36.1 % | 39.2 % |
| `--person-height 0.4` (0.6) | 52.5 % | 40.9 % | 37.3 % | 40.6 % |

- **Recall rises by a third on one sequence and nearly doubles on the
  other, at the same precision.** People 1 s later are where the tracks
  put them to within 0.24-0.26 m (median) instead of 0.28-0.29 m.
- **Plans improve by about as much as with the reference people.**
  Within 3 s, 20.8 % of the plans came within 0.5 m of someone, against
  24.9 % (9 against 19, p = 0.087). The brain now tracked the person in 13
  of the 19 plans that came that close within 1 s, against 6 of 21.
- **This costs planning time.** With more tracks, 16 plans ran out of
  budget instead of 10, and 15 % took longer than 0.4 s instead of 11 %.
  It is off by default.

**Where the planning time goes** ([output](results/crowdbot_plan_time.txt)).
Every answer over 0.4 s was more than 90 % planning, not perception
(`nav_brain` now reports `plan_ms`). Planning time follows the number of
tracks and the goal's distance only weakly (r = 0.25 each). Two ways to
cut it did not work:
- **Capping the search that rejects risk** (`--hard-expansions`, before
  the least-risk search gets the full budget) gave the same plans in about
  the same time. The slow plans are not that search running out.
- **A smaller budget** brings the slowest plans under 0.4 s only at 10000
  expansions, and then 91 of the 377 plans fail (10 at 60000).

What is left is making each expansion cheaper, in the planner itself. A
profile put 72 % of the run in risk lookups: mostly finding where each
person is (by a binary search, though most lookups fall after the
forecast's last state) and the error function, plus 10 % hashing the
search's visited set. Answering those without a search, skipping the
error function where it is exactly 0, and a cheaper hash give the same
output on every frame, with 1.28 times less planner time: median 52 → 38
ms, 95th percentile 516 → 380 ms, 8 → 5 % of plans over 0.4 s. That is
about as far as identical plans go: most people a lookup weighs are
between 2 and 8 standard deviations away, each adding a little risk, and
a cache of repeated lookups (a fifth of them) saved instructions but not
time.

**The brain's own sensing among people who react** (`crowdbot_crossing
--tracked`, [output](results/crowdbot_crossing_tracked.txt)). The
crossings below, on the stitched tracks, with people reacting as fitted, at
0.5 m/s. `tracked` is the forecast planner on what a simulated 2D laser
sees and its tracker follows, as on THÖR (`thor_crossing --tracked`): 26.1
% of crossings collide, against 25.0 % for the same planner on the true
positions (9 against 8, p = 1). Against the still people (38.0 %), 10
against 21 (p = 0.071). It reached the goal in 98 % of the crossings,
taking 24.5 s against 21.9 s. The laser is simulated: people are discs,
and there is no clutter, so this measures the tracker and forecast in the
loop, not the real lidar's detection.

#### Planning in that crowd, with people who make room as these did

The same markets as crossings (`examples/crowdbot_crossing.rs`): the
tracks of all three sequences (`scripts/crowdbot_tracks.py`, 2.5 Hz), and
the space where people walked or Qolo drove. Every 2 s, a robot starts where
Qolo is and goes where Qolo was 10 m further on. It takes Qolo's own way
through the crowd, among the people it met: 92 crossings, none starting in
contact. The planners and the collision test are THÖR's, and Qolo itself, as
driven, is measured the same way
([output](results/crowdbot_crossing.txt)).

**A replay alone cannot judge a navigator here.** Replayed as recorded,
every navigator collides in 75-85 % of the crossings and Qolo in 4 %. The
reason shows when Qolo's own crossings are driven a little off
(`--shifted`, people as recorded):

| Qolo's path | 2 s earlier | 1 s earlier | as driven | 1 s later | 2 s later |
|---|---:|---:|---:|---:|---:|
| on it | 90 % | 57 % | 4 % | 0 % | 66 % |
| 0.5 m to its left | 90 % | 88 % | 82 % | 90 % | 98 % |

Six to nine people were within 3 m of Qolo at any time, and they left room
for it only where it was and when it was there. A robot half a metre to the
side, or two seconds off, meets people who never saw it coming. THÖR's
people walked with no robot in the room, so its replay is fair to any robot.
This one needs people who react, and they must react as these did.

**Learning how these people make room (`--fit`).** A robot drives Qolo's
path 2 s early or late, or 0.5 m to either side, among people who react to
it with THÖR's social force (`Reaction`). The fit searches strength, range
and look-ahead for the setting under which this robot gets the room the
real crowd gave Qolo. That room is measured as the clearance to the
nearest person over time, at its 5th, 10th, 25th and 50th percentiles
(0.29 / 0.38 / 0.55 / 0.76 m). The winner pushes four times as hard as on
THÖR (8 m/s² at contact) and lets people sidestep up to 2 m. Looking ahead
to the robot's closest approach did not fit better. On shifts it was not
fitted on (1 and 4 s, 1 m to the side):

| people | percentile error | time in contact |
|---|---:|---:|
| as recorded | 0.49 | 10.6 % |
| reacting as on THÖR | 0.26 | 5.3 % |
| reacting as fitted (`--react-crowd`) | 0.10 | 2.4 % |
| (Qolo as driven) | | 0.1 % |

The fit closes most of the gap, not all of it. Two things were tried
for the rest:
- **Looking ahead.** People react to where the robot will be closest
  within a few seconds. It did not fit better.
- **Removing Qolo's influence from the tracks** (`unreact`). Each person's
  sidestep for Qolo is subtracted from their track before they react to
  another robot. Otherwise a person who stepped left for Qolo walks
  straight into a robot 0.5 m to its left. This lowers the error on the
  check shifts only from 0.10 to 0.08, and the time in contact not at all
  (2.6 %).

What is left is mostly in the tracks, not the model. Of the moments a robot
2 s off Qolo's path is closer than 0.5 m to someone (people as recorded),
35 % are of a track that starts or ends within 0.8 s. That is a person
coming out from behind others, or a track breaking off, right next to the
robot, and no reaction can avoid it. With it, Qolo's path 1 s off
collides in 0-2 % of the crossings, as Qolo did. 2 s off it collides in
17-22 %, against 66-90 % with people as recorded. That 2 s figure is
roughly the floor for any robot that does not drive exactly as Qolo did.

**The navigators, with people as recorded, reacting as on THÖR, and
reacting as fitted:**

| navigator | as recorded | as on THÖR | as fitted | as fitted, 0.5 m/s |
|---|---:|---:|---:|---:|
| Qolo, as driven (about 0.43 m/s) | 4.3 % | | | |
| static (costmap obstacles) | 82.6 % | 66.3 % | 48.9 % | 48.9 % |
| **constant velocity forecast** | 75.0 % | 58.7 % | 42.4 % | **31.5 %** |
| Nav2-style (costmap, A*, DWA) | 84.8 % | 65.2 % | 37.0 % | 35.9 % |
| forecast, people stepping aside as fitted | 81.5 % | 60.9 % | 42.4 % | 37.0 % |
| forecast, its search knowing people step aside (`aside`) | | | 42.4 % | 32.6 % |

- **At Qolo's pace, among people who make room as these did, the forecast
  cuts the costmap's collisions by a third.** Paired on the same crossings,
  only the forecast collided in 11 and only the still people in 27
  (p = 0.014). The Nav2-style navigator also beats the still people (9
  against 21, p = 0.043).
- The forecast and the Nav2-style navigator do not differ (p = 0.64). At
  1 m/s, no pair of navigators differs significantly. Only a slow robot
  leaves people time to make room, and lets the forecast use it.
- Planning on people stepping aside as fitted (`anticipate`, `step_aside`)
  gains nothing over the plain forecast (p ≥ 0.4), as on THÖR.
- Nor does a search that knows people step aside, branch by branch
  (`aside`: robot_navigation's `SpaceTimeAstar::step_aside` with the
  fitted reaction, `nav_brain --step-aside`;
  [output](results/crowdbot_crossing_aside.txt)). It collides as often
  as the plain forecast at 1 m/s (42.4 %) and about as often at 0.5 m/s
  (32.6 % against 31.5 %; only it collided in 14 crossings, only the
  forecast in 13, p = 1), and it arrives a little sooner (21.3 s against
  22.7 s at 0.5 m/s). The forecast's spread (0.15 m/s) already keeps the
  plan wider of people than their sidestep would: on a corridor `nav_brain`
  plans the same way with and without `--step-aside`, and only with that
  spread near 0 does it swerve less (0.85 m against 0.95 m).
- Every navigator still collides several times as often as Qolo did.
  Part of that is the fitted crowd's floor above. The rest is a robot that
  goes straight where Qolo waited, threaded and slowed down; 0.5 m/s is
  still faster than Qolo's 0.43 m/s average.

**Stitching the broken tracks** (`crowdbot_tracks.py --stitch`,
[output](results/crowdbot_crossing_stitched.txt)). A track that ends is
joined to one that starts within 1 s, within 0.5 m of where the first was
heading, and the gap is filled in a straight line. That makes 889 joins
over the three sequences, and 3341 tracks become 2452.
- **Fewer close moments come from breaking tracks.** Of the close moments
  above, those at a track that starts or ends fell from 35 % to 20 %.
- **The fitted crowd's floor fell.** With people reacting as fitted, Qolo's
  path 4 s later collides in 21 % of the crossings instead of 53 %. The
  floor at 2 s off is unchanged (17-22 %), as is 0-2 % at 1 s.
- **The fit holds.** The same `crowd_reaction` scores 0.066 on the check
  shifts (time in contact 2.0 %); THÖR's reaction scores 0.20.
- **The navigators rank as before.** On the stitched tracks:

| navigator | as recorded | as fitted | as fitted, 0.5 m/s |
|---|---:|---:|---:|
| Qolo, as driven | 4.3 % | | |
| static (costmap obstacles) | 83.7 % | 34.8 % | 38.0 % |
| **constant velocity forecast** | 63.0 % | 41.3 % | **25.0 %** |
| Nav2-style (costmap, A*, DWA) | 85.9 % | 34.8 % | 28.3 % |
| forecast, people stepping aside as fitted | 77.2 % | 41.3 % | 26.1 % |
| forecast, its search knowing people step aside (`aside`) | | 39.1 % | |

  At 0.5 m/s, the forecast still beats the still people (9 against 21,
  p = 0.043; 11 against 27, p = 0.014 unstitched). At 1 m/s, neither the
  forecast nor the Nav2-style navigator beats them (p = 0.41 and 1).
  Replayed as recorded, the forecast now beats the still people too (8
  against 27, p = 0.002), where unstitched it did not.

**Slowing down near people.** Qolo kept about 0.5 m/s however many people
were around it (its speed and the number within 3 m barely correlate), so
there is no speed rule to learn from it. A simple one instead:
`THOR_SLOW_S` caps the planner's speed at the clearance to the nearest
person, covered in that many seconds (at least 0.3 m/s, at most 1 m/s).
Among people reacting as fitted
([output](results/crowdbot_crossing_slow.txt)):

| `THOR_SLOW_S` | off (1 m/s) | 0.5 s | 1 s | 1.5 s |
|---|---:|---:|---:|---:|
| static | 48.9 % | 48.9 % | 38.0 % | 45.7 % |
| constant velocity | 42.4 % | 39.1 % | **26.1 %** | 32.6 % |
| its mean time | 12.4 s | 13.2 s | 16.1 s | 20.4 s |

- At 1 s, the forecast collides in 26.1 % of the crossings, the fewest of
  any setting here. That is fewer than at a steady 0.5 m/s (31.5 %), and it
  arrives in 16 s instead of 23 s.
- Paired with the forecast at 1 m/s on the same crossings: 7 against 22,
  p = 0.008. That is 0.024 after correcting for picking the best of three
  settings on the same data.
- **On THÖR the same rule hurts**
  ([output](results/thor_crossing_16_slow.txt)). The forecast's collisions
  rise from 5.3 % to 22.6 % (36 against 0), and from 4.8 % to 12.0 % with
  people who step aside. There, people who do not expect a robot walk into
  one that slows in their way.
- **Slowing down only where it pays.** Two ways to tell the places apart
  were tried:
  - *Whether people make room.* People near the robot ending up farther
    from it than a constant-velocity guess made 1.2 s before. This does not
    work: it averages about 0 everywhere (−0.004 to −0.012 m), on THÖR and
    on CrowdBot, with people reacting or not. People's sidesteps for the
    robot are lost in their own turns and in the tracking noise.
  - *How crowded it is.* A person in CrowdBot has a median of 5 others
    within 3 m, one in THÖR 2. So `THOR_SLOW_CROWD=5` slows down only with
    at least five people within 3 m of the robot. The 5 was chosen from
    that median, before any crossing was run.
  
  Density is a compromise, not a fix
  (outputs: [CrowdBot](results/crowdbot_crossing_slow.txt),
  [THÖR](results/thor_crossing_16_slow.txt)):

  | the forecast, collisions | off | always | at 5 within 3 m |
  |---|---:|---:|---:|
  | CrowdBot, people as fitted | 42.4 % | 26.1 % | 31.5 % (10 vs 20, p = 0.10) |
  | THÖR, people as recorded | 5.3 % | 22.6 % | 8.7 % (7 vs 0, p = 0.016) |
  | THÖR, people step aside | 4.8 % | 12.0 % | 5.8 % (2 vs 0, p = 0.50) |

  It takes away most of the harm on THÖR, and most of the gain on CrowdBot
  with it. Slowing down pays only where people make room as these did, and
  the robot cannot yet tell when they will. It stays off by default.

### A legged robot in a physics simulator

Above, the robot is a point that moves exactly where it plans. Here it is a
Unitree Go2 with legs, in MuJoCo, with the same brain. The body is
`scripts/go2/go2_thor.py` and the brain is `examples/go2_brain.rs`; they
exchange one JSON line each way.

- **Body (Python, MuJoCo):** the Go2 from MuJoCo Menagerie, torque-driven,
  walked by a trot (`scripts/go2/trot.py`: foot placement from a commanded
  body velocity, leg IK, joint PD at 500 Hz). The room's walls are boxes.
  Each recorded person is a 1.7 m capsule moved along their track. They
  push the robot and can knock it over.
- **Senses:** a 360-beam laser cast by MuJoCo (`mj_multiRay`) from 0.5 m up
  on the robot, 8 m range, 2 cm noise, 10 scans a second.
- **Brain (Rust):** each scan goes to the detector and tracker of the
  section above. Every 0.4 s it plans 3 s ahead for a robot of 0.35 m
  radius (the Go2 is 0.7 m long), with the forecast and the least-risk
  fallback.
- **Back to the body:** the body follows the plan with velocity
  feed-forward and position feedback, turning to face where it walks. It is
  not told where people are.

<p align="center"><img src="docs/media/thor_go2_mujoco.gif" width="80%" alt="A Unitree Go2 in MuJoCo walks across the THÖR lab between recorded people (blue capsules). Yellow dots are its laser detections, red lines are its tracks 3 s ahead and the orange line is its plan. It lets a person pass and reaches the green goal in 8.2 s without contact"></p>

The same 208 crossings, each three times with different laser noise
([all runs](results/thor_crossing_16_go2_variants.jsonl),
[summary](results/thor_crossing_16_go2_variants.txt),
[seed 0 against Nav2](results/thor_crossing_16_go2_mujoco.txt)):

| robot | collisions (3 seeds) | physical contact | falls | reached | mean time |
|---|---:|---:|---:|---:|---:|
| point robot, laser and tracker (`tracked` above) | 6.2 % | | | 100 % | 7.9 s |
| **Go2 in MuJoCo, laser and tracker** | **15.4 %** (13.5, 16.3, 16.3) | 17.5 % | 7.4 % | 93 % | 10.7 s |
| *real Nav2, DWB, point robot* | *31.2 %* | | | *97 %* | *10.3 s* |

The mean time is over the crossings that arrived.

**With legs, it still collides about half as often as Nav2 does without
them.** In the paired comparison on seed 0, Nav2 with DWB was the only one
to collide in 40 crossings and the Go2 in 3 (p = 3e-9).

#### What the body costs

The same brain also drives a point with no legs that moves as commanded,
either at once or reaching the commanded velocity with a 0.3 s time
constant, about as fast as the trot does. Its laser, people and scoring
are the same as the Go2's (`GO2_IDEAL`). Each row is the mean over three
seeds of laser noise, except the instant point's, which is seed 0 only.

| body | collisions | at the start | later |
|---|---:|---:|---:|
| point, at once, planned 0.35 m wide as for the Go2 | 5.8 % | 5.3 % | 0.5 % |
| point, 0.3 s to speed | 11.5 % | | |
| point, 0.3 s to speed, **planned for it** | 9.9 % | | |
| Go2 | 15.4 % | | |
| Go2, **planned for a 0.3 s response** | 13.6 % | | |
| Go2, planned for its response and how fast it goes each way | 16.2 % | | |

**11 of the 208 crossings start in contact:** someone is within 0.5 m of
the start at the first instant, so every robot collides there.
- All but one of the instant point's collisions are among these 11.
- Every method above (`cv`, `static`, the Nav2-style navigator and real
  Nav2) collides in 10 or 11 of them. `thor_crossing` scores from the
  robot's first step, by which time one of the 11 is clear.
- About 5 % is the floor of this benchmark.

**Above that floor, the cost is in two parts, about equal.**
- **Time to change speed:** the lagging point collided in 13 crossings
  that the instant point did not, and the reverse never happened
  (p = 2e-4).
- **The legs:** the Go2 against the lagging point, 34 crossings against
  10 over three seeds (p = 4e-4). The trot turns before it walks,
  sidesteps at most 0.4 m/s and backs off at 0.3 m/s.

Most of the Go2's extra collisions come in its first 2 s, setting off from
standing beside someone who is walking its way. In 22 of 26 of them, the
person closed the gap, mostly while the Go2 stood or backed away.

**A planner that knows the body's response helps the lagging point, a
little.** `SpaceTimeAstar::response_s` is new in robot-navigation. The
search carries a first-order model of the body from its current velocity
(`plan_from`), and checks the risk where the body will be as well as
where the plan is.
- Lagging point: it collided in 6 crossings where the plain planner did
  not, and the plain planner in 16 where it did not (p = 0.05).
- Go2: 16 against 27 (p = 0.13).

**Modelling the legs as well does not help.** `SpaceTimeAstar::body_limits`
gives the modelled body a heading that turns at a limited rate, and
separate limits forward, sideways and backward. For the Go2: 1.0, 0.4 and
0.3 m/s, turning at 1 rad/s (`--limits`). It predicts where the Go2 will
be 1 s later better than the response alone does: median error 0.30 m,
against 0.37 m, and 0.46 m for following the plan exactly. But it
collides more: in 32 crossings where the response-only planner did not,
and that planner in 16 where it did not (p = 0.03).

On the 28 crossings where the Go2 collides, a third of the planning
cycles find no plan under the risk threshold, whichever model is used.
Knowing the body better does not make an escape possible: someone walking
at 1 m/s into a robot that backs off at 0.3 m/s cannot be planned around.

Other changes, each run once on the 208 crossings against the Go2's
13.5-16.3 % over three seeds, did not help:

- **Replanning:** every scan, 13.5 %; every 0.2 s, 13.9 %.
- **Following the plan:**
  - a stronger position gain, 18.8 %;
  - following it 0.2 s or 0.35 s ahead, 17.8 %;
  - sidestepping up to 0.6 m/s, 15.4 %.
- **Planning:**
  - from where the body will be in 0.2 s, 16.8 %;
  - at 0.8 m/s, 15.4 %;
  - for a 0.4 m radius, 15.4 %;
  - for a 0.5 s response, 14.9 %.
- **Starting:** trotting in place before setting off, 16.8 %.
- **A safety layer:** under the plan, at the body's rate, it picks the
  velocity nearest the plan's that keeps 0.15 m clear of every track for
  1 s (`GO2_SHIELD`).
  - Go2: 14.6 % over three seeds (9 crossings saved, 4 lost, p = 0.27).
  - Lagging point: 9.6 %.

#### People who step aside

With the people of `--react` (the same social force, ported to
`scripts/go2/react.py`), the Go2 collides much less and falls far less
often:

| robot | people | collisions | falls | reached |
|---|---|---:|---:|---:|
| point robot, laser and tracker | step aside | 4.8 % | | 100 % |
| **Go2 in MuJoCo, laser and tracker** | **step aside** | **10.3 %** (9.6, 10.1, 11.1) | 1.9 % | 98 % |
| Nav2-style navigator (above) | step aside | 19.7 % | | 100 % |

Against the Go2 among recorded people, it collided in 37 fewer crossings
and 5 more over the three seeds (p = 4e-7). The gap to the point robot
remains.

What this leaves out:

- The controller is a hand-tuned trot, not a learned policy.
- Localization is perfect.
- The Go2 model is downloaded from MuJoCo Menagerie, not vendored.
- The people react only through the social force: they do not see the
  robot's body, only its centre.

The top of `scripts/go2/go2_thor.py` says how to run it, and its
environment variables set the variants above.

#### Counting on people to step aside

If people make way, could the robot plan on it? `--anticipate` shifts each
person's constant-velocity forecast by the same social force and spring
(`step_aside` in `examples/support/thor.rs`), against where the robot will
be. Same 208 crossings, people as recorded or stepping aside, paired
against the plain forecast (outputs:
[last plan](results/thor_crossing_16_anticipate.txt),
[stepping aside](results/thor_crossing_16_anticipate_react.txt);
[straight line](results/thor_crossing_16_anticipate_line.txt),
[stepping aside](results/thor_crossing_16_anticipate_line_react.txt)):

| forecast | collisions, recorded | collisions, stepping aside | mean time, stepping aside |
|---|---:|---:|---:|
| constant velocity | 5.3 % | 4.8 % | 7.6 s |
| + step aside from the last plan | 5.8 % (1 vs 0) | 4.8 % (0 vs 0) | 7.6 s |
| + step aside from the straight line to the goal | 8.2 % (6 vs 0, p = 0.03) | 4.8 % (0 vs 0) | 7.5 s |

Nothing to gain here: the forecast robot is already barely slower than
the costmap one (7.6 s against 7.4 s), so people making room cannot make
it much faster. Against the last
plan, which already avoids people, the expected sidestep is small. Against
the straight line it is large, and when people do not in fact step aside
the robot collides more.

### Knowing where people go does not help here (yet)

THÖR's participants walk between a few goals, so a forecaster that knows
them should do better. `--goal` adds one (`GoalForecaster` in
`examples/support/thor.rs`): the goals are where people stood still in the
experiment's *other* runs (5 to 13 per run, leave-one-run-out); each
walking person heads for each goal along the shortest way through the
walked space, their velocity turning onto it over 1.5 s, weighted by how
well their last 3.2 s and their heading fit; a constant-velocity mode
hedges with 20 %.

Forecast error of walking people, 1 / 2 / 3 s ahead
([output](results/thor_forecast_error.txt)):

| forecaster | most likely mode | best of modes |
|---|---:|---:|
| constant velocity | 0.20 / 0.51 / 0.91 m | 0.20 / 0.51 / 0.91 m |
| goal-directed | 0.27 / 0.69 / 1.17 m | 0.17 / 0.40 / 0.66 m |
| floor plan (`--floor`) | 0.20 / 0.50 / 0.88 m | 0.18 / 0.45 / 0.77 m |

The right future is usually among its modes, but it is often not the
most likely one, and over 3 s people mostly keep walking the way they
walk. The crossings agree (without the fallback, see below;
[output](results/thor_crossing_16_goal.txt),
[with people who step aside](results/thor_crossing_16_goal_react.txt)):

| world model | collisions | with people who step aside |
|---|---:|---:|
| static (costmap obstacles) | 30.3 % | 20.7 % |
| constant velocity | 16.3 % | 12.0 % |
| goal-directed | 22.1 % | 16.3 % |

Paired with constant velocity on the same crossings, only the goal model
collided in 18 and only constant velocity in 6 (p = 0.023; with people
who step aside 15 and 6, p = 0.078). It still beats the costmap's
obstacles (p = 0.036). Spreading the probability over several goals takes
weight off the straight continuation that is usually right, and the
planner's risk threshold then lets the robot into the gaps between modes.
The turning time and the two likelihood weights were looked at on the
same data (three values each, `GOAL_TAU`, `GOAL_KH`, `GOAL_KAPPA`); none
made the most likely mode beat constant velocity. Better goal inference
(or learning it, as `LearnedForecaster` could) is the open question.

### Without the fallback

`THOR_LEAST_RISK=0` turns the least-risk plan off: with no safe plan the
robot stands where it is, and people who do not see it walk into it
([output](results/thor_crossing_16.txt),
[with people who step aside](results/thor_crossing_16_react.txt)):

| world model | collisions (95 % CI) | reached goal | mean time | with people who step aside |
|---|---:|---:|---:|---:|
| static (costmap obstacles) | 30.3 % (24.4-36.8) | 100 % | 7.5 s | 20.7 % |
| constant velocity forecast | 16.3 % (11.9-22.0) | 88 % | 12.4 s | 12.0 % |

The forecast still halves the collisions (only it 13, only the static map
42, p = 0.0001), but it often finds no safe plan: crossings take 5 s
longer, 12 % do not finish in 40 s, and most of its collisions happen
while it stands. The costmap's still people gain nothing from the
fallback; it only helps a planner that can see where people are going.
The goal-directed forecast above was measured this way.

### The floor-plan forecast does not help here either

`--floor` uses `robot_navigation::FloorPlanForecaster`, which sends each
walking person along up to three shortest ways through the free cells
(here, the walked space of the run's other people), straightened by line
of sight, and keeps the straight way, weighted by how open the floor is
ahead. In the house of `robot-mission` it cuts the 3 s error from 2.0 m
to 1.1 m and the collisions with it ([mission_crowd](https://github.com/rsasaki0109/robot-mission#a-forecast-that-follows-the-floor-plan)).
Here its most likely way is about as good as constant velocity (table
above), but the spread over ways leaves the planner with no safe plan
more often. Without the fallback ([output](results/thor_crossing_16_floor.txt),
[with people who step aside](results/thor_crossing_16_floor_react.txt)):

| world model | collisions | reached | mean time | with people who step aside |
|---|---:|---:|---:|---:|
| static (costmap obstacles) | 30.3 % | 100 % | 7.5 s | 20.7 % |
| constant velocity | 16.3 % | 88 % | 12.4 s | 12.0 % |
| floor plan | 26.9 % | 84 % | 15.4 s | 17.8 % |

Only the floor plan collided in 25 crossings and only constant velocity
in 3 (p < 0.0001). With the fallback the gap closes to 6 against 0
(p = 0.031; with people who step aside 4 against 0, p = 0.125). THÖR's
lab is open and its walked space ragged, so walls seldom decide the way:
a floor plan helps where they do (the house), not in an open room.

## Montage GIFs

`examples/gif_montage.rs` puts GIFs side by side in one, in step, with a
label over each and an optional title: to show the same run planned three
ways, or several demos at once. Tiles that end first hold their last
frame (or `--loop`); each frame stores only what changed, so the montage
is about half the size of its inputs together.

```bash
cargo run --release --example gif_montage -- montage.gif \
    errand.gif=ERRAND errand_person.gif="ERRAND, PERSON ON STAIRS" \
    lift.gif=LIFT replan.gif=REPLAN --cols 2 --width 360 --title ROBOT-MISSION
```

Options: `--cols N`, `--width PX` (each tile), `--fps F` (default: the
inputs' own), `--title TEXT`, `--loop`, `--hold S` (at the end). Labels
are 5x7 capitals, digits and `.+-:/=*,()`.

## Versioning

Components are pinned by commit (`rev`) in `Cargo.toml`; `robo-planning`
follows `main` with the same specifier `robo-control` uses, so both share one
copy, and `Cargo.lock` records the exact commit. `robot_foresight` must be the
same revision that `robot-navigation` and `robot-manipulation` pin, and
`robot-navigation` the revision `robot-mission` pins, or their types would
not be shared; `tests/components.rs` fails to compile if they diverge. CI builds and tests the default features and `full`, and runs the
example. `full` needs Rust 1.89 (robot-perception's MSRV).

To move a component forward: update its `rev` in `Cargo.toml` and
`src/lib.rs`, run `cargo update -p <crate>`, then `cargo test --features full`.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
