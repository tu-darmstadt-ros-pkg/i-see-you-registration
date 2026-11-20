# I See You: Initial Multi-Robot LiDAR Registration with Mutual-Observation Checks

Jonathan Lichtenfeld, Oskar von Stryk — SIM Group, Technical University of Darmstadt

IEEE International Symposium on Safety, Security, and Rescue Robotics (SSRR) 2026

**Paper:** https://arxiv.org/abs/2611.26276 · **Project page:** https://tu-darmstadt-ros-pkg.github.io/i-see-you-registration

<p align="center">
  <img src="docs/static/teaser.jpg" width="450" alt="Four heterogeneous UGVs at a common staging area and their LiDAR scans aligned by our method">
</p>

Infrastructure-free, pre-mission registration of a multi-robot team from a single LiDAR scan per robot.
All robot pairs are registered with [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) and GICP.
Physical plausibility checks then reject impossible results: two robots cannot occupy the same space, and a
robot that should be visible in another robot's scan has to be there.
The accepted pairs are combined in a maximum spanning tree and refined in a pose graph.

This repository contains a ROS 2 node that takes one point cloud per robot, from topics or PCD files, shows the
result for confirmation and publishes it as static transforms.

## Installation

Tested on Ubuntu 24.04 with ROS 2 Jazzy.

```bash
sudo apt install ros-jazzy-gtsam libpcl-dev libflann-dev liblz4-dev libtbb-dev libyaml-cpp-dev

# Viewer (optional)
sudo add-apt-repository ppa:koide3/iridescence
sudo apt install libiridescence-dev

cd ~/ros2_ws/src
git clone https://github.com/tu-darmstadt-ros-pkg/i-see-you-registration.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select multi_robot_lidar_registration
```

KISS-Matcher and [small_gicp](https://github.com/koide3/small_gicp) are downloaded during the build.
KISS-Matcher comes from [our fork](https://github.com/tu-darmstadt-ros-pkg/KISS-Matcher), which makes its results
repeatable and fixes noise thresholds that did not follow the configuration.
Without [Iridescence](https://github.com/koide3/iridescence) the node is built without the viewer and has to be
started with `gui:=false`.

## Try it on the dataset

Download the [dataset](https://tudatalib.ulb.tu-darmstadt.de/items/20fc6be7-d17c-4aee-8b3b-cd77c7400795) and
point `DATASET` to the extracted folder. Each example writes a two-line config and starts the node.

```bash
export DATASET=/path/to/dataset
```

**All pairs accepted** — `lab/2026-05-21_10-45-56`. All six pairwise registrations pass the checks and the four
robots are registered.

```bash
printf 'snapshot: %s\nmutual_observation_check: true\n' $DATASET/snapshots/lab/2026-05-21_10-45-56 > /tmp/accepted.yaml
ros2 launch multi_robot_lidar_registration register.launch.py config:=/tmp/accepted.yaml
```

**Pairs rejected** — `walkway/2026-05-21_10-52-54`. Four of the six pairwise registrations are wrong and get
rejected: one makes two robots overlap, and in all four a robot should see the other one but does not. One of
these pairs is recovered by the retry along the spanning tree. Three robots are registered; `ec_scout` has no
accepted pair left and stays unregistered instead of being placed at a wrong pose.

```bash
printf 'snapshot: %s\nmutual_observation_check: true\n' $DATASET/snapshots/walkway/2026-05-21_10-52-54 > /tmp/rejected.yaml
ros2 launch multi_robot_lidar_registration register.launch.py config:=/tmp/rejected.yaml
```

Set `mutual_observation_check: false` in the second example to see what the bounding-box check catches on its own.

## Usage

```bash
ros2 launch multi_robot_lidar_registration register.launch.py config:=/path/to/config.yaml
```

The node opens a window that shows what it is doing: which scans it is still waiting for, then the progress of
the registration, and finally the aligned scans, the robot boxes and the outcome of every robot pair.

- **Accept** publishes one static transform per registered robot, from the frame of the reference robot to the
  frame of that robot. The window stays open and confirms what was published.
- **Reject** closes the window without publishing.
- **Register again** collects new scans and starts over, at any time.

The transforms are available on `/tf_static` for as long as the node runs, i.e. until the window is closed.
If a scan does not arrive in time, the window names the robots that are missing and offers to try again.

| Launch argument | Default | |
|---|---|---|
| `config` | | Configuration file, see below |
| `gui` | `true` | `false`: no window, the result is published without confirmation |
| `output_file` | | Write poses and pair outcomes to this YAML file |
| `use_sim_time` | `false` | Set when playing back a bag with `--clock` |

### Input

The registration needs, per robot, one **gravity-aligned** point cloud (z up) and an approximate bounding box of
the robot body in the frame of that cloud. The three example files in
[`multi_robot_lidar_registration/config`](multi_robot_lidar_registration/config) show the options.

| Source | Config | Gravity alignment |
|---|---|---|
| Topic | [`example_topics.yaml`](multi_robot_lidar_registration/config/example_topics.yaml) | The cloud is taken as aligned, unless `imu_topic` is set. The mean acceleration is then used to level the scan. |
| PCD file | [`example_pcd.yaml`](multi_robot_lidar_registration/config/example_pcd.yaml) | The cloud is taken as aligned, unless the acceleration measured at rest (pointing up, as an IMU reports it) is given in the config or in a `.gravity` file next to the PCD. |
| Dataset snapshot | [`example_dataset.yaml`](multi_robot_lidar_registration/config/example_dataset.yaml) | Read from the snapshot, together with the boxes and fields of view. |

The robots have to stand still while the scans are collected. Messages of one topic are merged as they are, so
they have to share a frame; an IMU has to measure in the frame of the cloud.

### Published transforms

For every registered robot except the reference, the node publishes `reference frame → robot frame`, where a
robot's frame is `frame_id` from the config, by default the frame of its point cloud messages.
The transform relates the frames the clouds arrived in, also if the node levelled them itself.
Each frame should be the root of its robot's TF tree, e.g. the map frame, because a frame can only have one parent.
The frames of the robots have to differ. If the robots publish under the same frame name, e.g. because the drivers
are not namespaced, set a distinct `frame_id` for each.

A robot that could not be registered gets no transform. The other robots are still published.

### Plausibility checks

- **Bounding-box check** (always on): rejects a pairwise registration that makes the two robot boxes overlap.
- **Mutual-observation check** (`mutual_observation_check: true`): rejects a pairwise registration if a robot
  has scanned the place where the other one should be and found it empty. It depends on the LiDAR position and
  field of view, which default to the origin of the cloud and to what the scan covers. Set `sensor_pose` and
  `fov` if that does not describe the sensor.

A passed check does not prove a registration; it only means it could not be disproved. Check the result in the
viewer before accepting it.

## Acknowledgements

This package builds on
[KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) (MIT) for global registration,
[small_gicp](https://github.com/koide3/small_gicp) (MIT) for GICP refinement,
[GTSAM](https://github.com/borglab/gtsam) (BSD) for pose-graph optimisation and
[Iridescence](https://github.com/koide3/iridescence) (MIT) for the viewer.

## Citation

```bibtex
@inproceedings{lichtenfeld2026iseeyou,
  author    = {Lichtenfeld, Jonathan and von Stryk, Oskar},
  title     = {I See You: Initial Multi-Robot LiDAR Registration with Mutual-Observation Checks},
  booktitle = {Proc. IEEE Int. Symp. Safety, Security, and Rescue Robotics (SSRR)},
  year      = {2026},
}
```
