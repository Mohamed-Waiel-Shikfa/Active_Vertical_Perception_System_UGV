# Changelog

Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versioning: [Semantic Versioning](https://semver.org/).
Below 1.0.0, config keys, ROS topics and the scripting API may change in any minor release.

## [Unreleased]

Public research snapshot following `v0.1.0`. See the [research status](README.md#research-status) for the current scope and limitations.

### Changed
- Topic names follow the real Jackal: the sim namespace is `j100_0924_sim` (real robot `j100_0924`), and sim-only ROS topics moved from `/greenhouse/...` into `<ns>/greenhouse/...` (`eval/*`, `ground_truth`, `physics`, `nav/odom`, `viz/graph`). Gazebo-internal gz names are unchanged.
- One Lichtblick layout for the real robot and the sim: `tools/make_layout.py` writes `config/lichtblick-real.json` and `config/lichtblick-sim.json` (replaces `config/foxglove-layout.json`).
- The System graph panel finds `<ns>/greenhouse/viz/graph` under any namespace.

### Fixed
- Include both Lichtblick layouts and the scenario example in the Docker build context so the image's unit tests can read them.
- Refresh the Jazzy Nav2 package lock to 1.3.14 after the pinned 1.3.13 binaries left the ROS APT repository.

## [0.1.0] - 2026-11-14

First public release: a Gazebo simulation of a Clearpath Jackal in a greenhouse, a test bed for active vertical perception. It is research code in progress; state estimation from sensors and mapping are not implemented yet (navigation uses the simulator's true pose).

### Added
- Clearpath Jackal J100 with an FPB30 vertical lift on the rear deck and two cameras on 3-axis gimbals under the carriage, all in one Docker container (`run.sh`; the host needs no ROS).
- Greenhouse on a physically uneven heightfield (terrain from Virtual Maize Field, GPL-3, see `THIRD_PARTY_NOTICES.md`), with live terrain, friction and wheel-slip settings.
- Gazebo window with a drive panel, keyboard driving, lift and gimbal controls.
- Navigation with Nav2 (Smac 2D planner, Regulated Pure Pursuit) using the simulator's true pose.
- 2D lidar (SICK TiM551) on `sensor_msgs/LaserScan`.
- Scripting API (`self_driving/`) and replayable scenario files with live perturbation objects (person, robot, fallen plant, fertiliser block).
- Visualisation hub for Foxglove/Lichtblick, presentation demos, and a printable rear-deck mount (`cad/`).
- Headless, smoke-test and dry-run modes, a unit-test suite, and technical documentation in `docs/`.
