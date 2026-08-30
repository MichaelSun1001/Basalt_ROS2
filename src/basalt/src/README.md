[![pipeline status](https://gitlab.com/VladyslavUsenko/basalt/badges/master/pipeline.svg)](https://gitlab.com/VladyslavUsenko/basalt/commits/master)

## Basalt
For more information see https://vision.in.tum.de/research/vslam/basalt

![teaser](doc/img/teaser.png)

This project contains tools for:
* Camera, IMU and motion capture calibration.
* Visual-inertial odometry and mapping.
* Simulated environment to test different components of the system.

Some reusable components of the system are available as a separate [header-only library](https://gitlab.com/VladyslavUsenko/basalt-headers) ([Documentation](https://vladyslavusenko.gitlab.io/basalt-headers/)).

There is also a [Github mirror](https://github.com/VladyslavUsenko/basalt-mirror) of this project to enable easy forking.

## Related Publications
Visual-Inertial Odometry and Mapping:
* **Visual-Inertial Mapping with Non-Linear Factor Recovery**, V. Usenko, N. Demmel, D. Schubert, J. Stückler, D. Cremers, In IEEE Robotics and Automation Letters (RA-L) [[DOI:10.1109/LRA.2019.2961227]](https://doi.org/10.1109/LRA.2019.2961227) [[arXiv:1904.06504]](https://arxiv.org/abs/1904.06504).

Calibration (explains implemented camera models):
* **The Double Sphere Camera Model**, V. Usenko and N. Demmel and D. Cremers, In 2018 International Conference on 3D Vision (3DV), [[DOI:10.1109/3DV.2018.00069]](https://doi.org/10.1109/3DV.2018.00069), [[arXiv:1807.08957]](https://arxiv.org/abs/1807.08957).

Calibration (demonstrates how these tools can be used for dataset calibration):
* **The TUM VI Benchmark for Evaluating Visual-Inertial Odometry**, D. Schubert, T. Goll,  N. Demmel, V. Usenko, J. Stückler, D. Cremers, In 2018 International Conference on Intelligent Robots and Systems (IROS), [[DOI:10.1109/IROS.2018.8593419]](https://doi.org/10.1109/IROS.2018.8593419), [[arXiv:1804.06120]](https://arxiv.org/abs/1804.06120).

Calibration (describes B-spline trajectory representation used in camera-IMU calibration):
* **Efficient Derivative Computation for Cumulative B-Splines on Lie Groups**, C. Sommer, V. Usenko, D. Schubert, N. Demmel, D. Cremers, In 2020 Conference on Computer Vision and Pattern Recognition (CVPR), [[DOI:10.1109/CVPR42600.2020.01116]](https://doi.org/10.1109/CVPR42600.2020.01116), [[arXiv:1911.08860]](https://arxiv.org/abs/1911.08860).

Optimization (describes square-root optimization and marginalization used in VIO/VO):
* **Square Root Marginalization for Sliding-Window Bundle Adjustment**, N. Demmel, D. Schubert, C. Sommer, D. Cremers, V. Usenko, In 2021 International Conference on Computer Vision (ICCV), [[arXiv:2109.02182]](https://arxiv.org/abs/2109.02182)


## Installation
### Binary installation from GitLab releases (Ubuntu 22.04+ amd64, MacOS 26+ arm64)
Install the latest published release into `~/.local`:
```
curl -LsSf https://gitlab.com/VladyslavUsenko/basalt/-/raw/master/scripts/install.sh | sh
```
The installer places binaries in `~/.local/bin`, libraries in `~/.local/lib`, and data files in `~/.local/etc/basalt`.

### ROS 2 Humble source installation (APT-first)

This adaptation reads ROS 2 bags through `rosbag2`. Both SQLite3 (`.db3`) and
MCAP storage are supported, either as a bag directory containing
`metadata.yaml` or as a direct storage file. Source the Humble environment and
use the normal presets:

```
source /opt/ros/humble/setup.bash
cmake --preset release
cmake --build --preset release -j8
ctest --preset release
```

The presets use system/ROS APT packages and the sibling installs at
`../../../install/opengv` and `../../../install/basalt-headers`. Use
`--dataset-type rosbag2`, `--dataset-type db3`, or `--dataset-type mcap` when
opening ROS 2 bags. The input must use ROS 2 CDR serialization and official
`sensor_msgs/msg/Image`, `sensor_msgs/msg/CompressedImage`,
`sensor_msgs/msg/Imu`, `geometry_msgs/msg/TransformStamped`,
`geometry_msgs/msg/PoseStamped`, or `geometry_msgs/msg/PointStamped`
definitions. Raw images must be single-channel 8/16-bit; compressed images
must decode to the same. ROS 1 `.bag` files and custom message definitions are
not read by this Humble build; convert historical data to a ROS 2 CDR bag with
an external tool before running Basalt.

The adapted source is also a standard `ament_cmake` package. From the enclosing
`basalt` project directory, keep all colcon products inside that project and
run an installed tool through ROS 2 as follows:

```
source /opt/ros/humble/setup.bash
colcon --log-base log/colcon build \
  --base-paths src/basalt/src \
  --build-base build/colcon \
  --install-base install/colcon \
  --packages-select basalt \
  --cmake-args -GNinja -DCMAKE_BUILD_TYPE=Release
source install/colcon/setup.bash
ros2 run basalt basalt_vio --help
```

Run the same 26-test suite through colcon with the same explicit source path:

```
colcon --log-base log/colcon-test test \
  --base-paths src/basalt/src \
  --build-base build/colcon \
  --install-base install/colcon \
  --packages-select basalt
colcon test-result --test-result-base build/colcon
```

### Optional upstream vcpkg build

The upstream vcpkg flow is retained as an explicit `vcpkg-release` preset, but
is not used by the APT-first build. It installs its complete manifest rather
than only packages missing from APT.

```
git clone --recursive https://gitlab.com/VladyslavUsenko/basalt.git
cd basalt
# If you cloned without --recursive, fetch the vcpkg submodule:
# git submodule update --init thirdparty/vcpkg

# Bootstrap vcpkg once if needed:
# ./thirdparty/vcpkg/bootstrap-vcpkg.sh -disableMetrics

cmake --preset vcpkg-release
cmake --build --preset vcpkg-release -j8
ctest --preset vcpkg-release
```

On macOS, build the release preset and then package the release artifact:
```
cmake --preset release
cmake --build --preset release -j8
./scripts/package_macos_release.sh <tag>
```

## Usage
* [Camera, IMU and Mocap calibration. (TUM-VI, Euroc, UZH-FPV and Kalibr datasets)](doc/Calibration.md)
* [Visual-inertial odometry and mapping. (TUM-VI and Euroc datasets)](doc/VioMapping.md)
* [Visual odometry (no IMU). (KITTI dataset)](doc/Vo.md)
* [Simulation tools to test different components of the system.](doc/Simulation.md)
* [Batch evaluation tutorial (ICCV'21 experiments)](doc/BatchEvaluation.md)

## Device support
* [Tutorial on Camera-IMU and Motion capture calibration with Realsense T265.](doc/Realsense.md)

## Licence
The code is provided under a BSD 3-clause license. See the LICENSE file for details.
Note also the different licenses of thirdparty code.

Some improvements are ported back from the fork
[granite](https://github.com/DLR-RM/granite) (MIT license).
