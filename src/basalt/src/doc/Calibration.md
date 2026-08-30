# Calibration

## ROS 2 bag requirements

This Humble build accepts only ROS 2 bags serialized as CDR. A dataset path can
be a rosbag2 directory containing `metadata.yaml`, a direct SQLite3 `.db3`
file, or a direct `.mcap` file. Use `--dataset-type rosbag2` to detect either
supported storage backend, or use `db3`/`mcap` to require a particular backend.

The bag reader accepts only these official ROS 2 message definitions:

* Camera: `sensor_msgs/msg/Image` (`mono8`, `8UC1`, `mono16`, or `16UC1`), or
  `sensor_msgs/msg/CompressedImage` whose payload decodes to a single-channel
  8-bit or 16-bit image.
* IMU: `sensor_msgs/msg/Imu`.
* Optional motion capture/ground truth: `geometry_msgs/msg/TransformStamped`,
  `geometry_msgs/msg/PoseStamped`, or `geometry_msgs/msg/PointStamped`.

Some upstream calibration datasets are distributed as legacy ROS 1 `.bag`
files. Basalt does not open those files. Convert them outside Basalt with a
conversion tool that emits a ROS 2 CDR bag, verify the result with
`ros2 bag info`, and pass only the resulting rosbag2 directory, `.db3`, or
`.mcap` file to the commands below. For split bags, pass the directory so every
storage file listed by `metadata.yaml` is available.

Here, we explain how to use the calibration tools with converted ROS 2 versions
of [TUM-VI](https://vision.in.tum.de/data/datasets/visual-inertial-dataset),
[EuRoC](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets),
[UZH-FPV](http://rpg.ifi.uzh.ch/uzh-fpv.html), and
[Kalibr](https://github.com/ethz-asl/kalibr/wiki/downloads) datasets as examples.


## TUM-VI dataset

Prepare the camera and camera-IMU sequences as ROS 2 bags, then set their
paths. The examples use directories; a direct `.db3` or `.mcap` file is also
valid:

```bash
TUMVI_CAMERA_BAG=/data/tumvi_calib_data/ros2-camera-calibration
TUMVI_IMU_BAG=/data/tumvi_calib_data/ros2-camera-imu-calibration
```

### Camera calibration
Run the camera calibration:
```bash
basalt_calibrate --dataset-path "${TUMVI_CAMERA_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_6x6.json --result-path ~/tumvi_calib_result/ --cam-types ds ds
```
The command line options have the following meaning:
* `--dataset-path` path to the dataset.
* `--dataset-type` ROS 2 bag input mode: `rosbag2`, `db3`, or `mcap`.
* `--result-path` path to the folder where the resulting calibration and intermediate results will be stored.
* `--aprilgrid` path to the configuration file for the aprilgrid.
* `--cam-types` camera models for the image streams in the dataset. For more details see [arXiv:1807.08957](https://arxiv.org/abs/1807.08957).

After that, you should see the calibration GUI:
![tumvi_cam_calib](/doc/img/tumvi_cam_calib.png)

The buttons in the GUI are located in the order which you should follow to calibrate the camera. After pressing a button the system will print the output to the command line:
* `load_dataset` loads the dataset.
* `detect_corners` starts corner detection in the background thread. Since it is the most time consuming part of the calibration process, the detected corners are cached and loaded if you run the executable again pointing to the same result folder path.
* `init_cam_intr` computes an initial guess for camera intrinsics.
* `init_cam_poses` computes an initial guess for camera poses given the current intrinsics.
* `init_cam_extr` computes an initial transformation between the cameras.
* `init_opt` initializes optimization and shows the projected points given the current calibration and camera poses.
* `optimize` runs an iteration of the optimization and visualizes the result. You should press this button until the error printed in the console output stops decreasing and the optimization converges. Alternatively, you can use the `opt_until_converge` checkbox that will run the optimization until it converges automatically.
* `save_calib` saves the current calibration as `calibration.json` in the result folder.
* `compute_vign` **(Experimental)** computes a radially-symmetric vignetting for the cameras. For the algorithm to work, **the calibration pattern should be static (camera moving around it) and have a constant lighting throughout the calibration sequence**. If you run `compute_vign` you should press `save_calib` afterwards. The png images with vignetting will also be stored in the result folder.

You can also control the process using the following buttons:
* `show_frame` slider to switch between the frames in the sequence.
* `show_corners` toggles the visibility of the detected corners shown in red.
* `show_corners_rejected` toggles the visibility of rejected corners. Works only when `show_corners` is enabled.
* `show_init_reproj` shows the initial reprojections computed by the `init_cam_poses` step.
* `show_opt` shows reprojected corners with the current estimate of the intrinsics and poses.
* `show_vign` toggles the visibility of the points used for vignetting estimation. The points are distributed across white areas of the pattern.
* `show_ids` toggles the ID visualization for every point.
* `huber_thresh` controls the threshold for the huber norm in pixels for the optimization.
* `opt_intr` controls if the optimization can change the intrinsics. For some datasets it might be helpful to disable this option for several first iterations of the optimization.
* `opt_until_converge` runs the optimization until convergence.
* `stop_thresh` defines the stopping criteria. Optimization will stop when the maximum increment is smaller than this value.


### Camera + IMU + Mocap calibration
After calibrating the camera you can run the camera + IMU + Mocap calibration. The result path should point to the **same folder as before**:
```bash
basalt_calibrate_imu --dataset-path "${TUMVI_IMU_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_6x6.json --result-path ~/tumvi_calib_result/ --gyro-noise-std 0.000282 --accel-noise-std 0.016 --gyro-bias-std 0.0001 --accel-bias-std 0.001
```
The command line options for the IMU noise are continous-time and defined as in [Kalibr](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model):
* `--gyro-noise-std` gyroscope white noise.
* `--accel-noise-std` accelerometer white noise.
* `--gyro-bias-std` gyroscope random walk.
* `--accel-bias-std` accelerometer random walk.

![tumvi_imu_calib](/doc/img/tumvi_imu_calib.png)

The buttons in the GUI are located in the order which you need to follow to calibrate the camera-IMU setup:
* `load_dataset`, `detect_corners`, `init_cam_poses` same as above.
* `init_cam_imu` initializes the rotation between camera and IMU by aligning rotation velocities of the camera to the gyro data.
* `init_opt` initializes the optimization. Shows reprojected corners in magenta and the estimated values from the spline as solid lines below.
* `optimize` runs an iteration of the optimization. You should press it several times until convergence before proceeding to next steps. Alternatively, you can use the `opt_until_converge` checkbox that will run the optimization until it converges automatically.
* `init_mocap` initializes the transformation from the Aprilgrid calibration pattern to the Mocap coordinate system.
* `save_calib` save the current calibration as `calibration.json` in the result folder.
* `save_mocap_calib` save the current Mocap to IMU calibration as `mocap_calibration.json` in the result folder.

You can also control the visualization using the following buttons:
* `show_frame` - `show_ids` the same as above.
* `show_spline` toggles the visibility of enabled measurements (accel, gyro, position, velocity) generated from the spline that we optimize.
* `show_data` toggles the visibility of raw data contained in the dataset.
* `show_accel` shows accelerometer data.
* `show_gyro` shows gyroscope data.
* `show_pos` shows spline position for `show_spline` and positions generated from camera pose initialization transformed into IMU coordinate frame for `show_data`.
* `show_rot_error` shows the rotation error between spline and camera pose initializations transformed into IMU coordinate frame.
* `show_mocap` shows the mocap marker position transformed to the IMU frame.
* `show_mocap_rot_error` shows rotation between the spline and Mocap measurements.
* `show_mocap_rot_vel` shows the rotation velocity computed from the Mocap.

The following options control the optimization process:
* `opt_intr` enables optimization of intrinsics. Usually should be disabled for the camera-IMU calibration.
* `opt_poses` enables optimization based camera pose initialization. Sometimes helps to better initialize the spline before running optimization with `opt_corners`.
* `opt_corners` enables optimization based on reprojection corner positions **(should be used by default)**.
* `opt_cam_time_offset` computes the time offset between camera and the IMU. This option should be used only for refinement when the optimization already converged.
* `opt_imu_scale` enables IMU axis scaling, rotation and misalignment calibration. This option should be used only for refinement when the optimization already converged.
* `opt_mocap` enables Mocap optimization. You should run it only after pressing `init_mocap`.
* `huber_thresh` controls the threshold for the huber norm in pixels for the optimization.
* `opt_until_convg` runs the optimization until convergence.
* `stop_thresh` defines the stopping criteria. Optimization will stop when the maximum increment is smaller than this value.


**NOTE:** In this case we use a pre-calibrated sequence, so most refinements or
Mocap-to-IMU calibration will not have any visible effect. To test this
functionality, obtain the raw sequences from the TUM-VI dataset page and
convert them to ROS 2 CDR bags before using them with Basalt.

## EuRoC dataset

Prepare ROS 2 versions of the camera and camera-IMU calibration sequences:

```bash
EUROC_CAMERA_BAG=/data/euroc_calib_data/ros2-camera-calibration
EUROC_IMU_BAG=/data/euroc_calib_data/ros2-camera-imu-calibration
```

### Camera calibration
Run the camera calibration:
```bash
basalt_calibrate --dataset-path "${EUROC_CAMERA_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_6x6.json --result-path ~/euroc_calib_result/ --cam-types ds ds
```
![euroc_cam_calib](/doc/img/euroc_cam_calib.png)

### Camera + IMU calibration
After calibrating the camera you can run the camera + IMU calibration. The result-path should point to the same folder as before:
```bash
basalt_calibrate_imu --dataset-path "${EUROC_IMU_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_6x6.json --result-path ~/euroc_calib_result/ --gyro-noise-std 0.000282 --accel-noise-std 0.016 --gyro-bias-std 0.0001 --accel-bias-std 0.001
```
![euroc_imu_calib](/doc/img/euroc_imu_calib.png)


## UZH dataset

Prepare ROS 2 versions of the camera and camera-IMU calibration sequences:

```bash
UZH_CAMERA_BAG=/data/uzh_calib_data/ros2-camera-calibration
UZH_IMU_BAG=/data/uzh_calib_data/ros2-camera-imu-calibration
```

### Camera calibration
Run the camera calibration:
```bash
basalt_calibrate --dataset-path "${UZH_CAMERA_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_5x4_uzh.json --result-path ~/uzh_calib_result/ --cam-types ds ds
```
![uzh_cam_calib](/doc/img/uzh_cam_calib.png)

### Camera + IMU calibration
After calibrating the camera you can run the camera + IMU calibration. The result-path should point to the same folder as before:
```bash
basalt_calibrate_imu --dataset-path "${UZH_IMU_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_5x4_uzh.json --result-path ~/uzh_calib_result/ --gyro-noise-std 0.05 --accel-noise-std 0.1 --gyro-bias-std 4e-5 --accel-bias-std 0.002
```
![uzh_imu_calib](/doc/img/uzh_imu_calib.png)


## Kalibr dataset

Obtain the [sample datasets](https://github.com/ethz-asl/kalibr/wiki/downloads),
convert the static and dynamic sequences to ROS 2 CDR bags, and set their paths:

```bash
KALIBR_STATIC_BAG=/data/kalibr_calib_data/ros2-static
KALIBR_DYNAMIC_BAG=/data/kalibr_calib_data/ros2-dynamic
```

### Camera calibration
Run the camera calibration:
```bash
basalt_calibrate --dataset-path "${KALIBR_STATIC_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_6x6.json --result-path ~/kalibr_calib_result/ --cam-types ds ds ds ds
```
![kalibr_cam_calib](/doc/img/kalibr_cam_calib.png)


### Camera + IMU calibration
After calibrating the camera you can run the camera + IMU calibration. The result-path should point to the same folder as before:
```bash
basalt_calibrate_imu --dataset-path "${KALIBR_DYNAMIC_BAG}" --dataset-type rosbag2 --aprilgrid ~/.local/etc/basalt/aprilgrid_6x6.json --result-path ~/kalibr_calib_result/ --gyro-noise-std 0.005 --accel-noise-std 0.01 --gyro-bias-std 4.0e-06 --accel-bias-std 0.0002
```
![kalibr_imu_calib](/doc/img/kalibr_imu_calib.png)
