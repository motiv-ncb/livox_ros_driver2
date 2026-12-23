# ROS2 jazzy fork

This fork is adapted to ROS2 (jazzy). We've cleaned up the file structure and Cmake procedure so that the driver can be built with `colcon build`.

It depends on [our fork of the Livox SDK2](https://github.com/tu-darmstadt-ros-pkg/Livox-SDK2/tree/jazzy) which is also adapted for use with colcon.

Original instructions see below.

## motiv-ncb's additions (branch `ros2-vitom`)

### `/lidar_temperature` (`sensor_msgs/Temperature`)

The LiDAR's core temperature, in degrees Celsius, each time the LiDAR pushes its
state. `header.stamp`: when it came, on this PC's clock; `header.frame_id`: the
LiDAR's frame (`frame_id` of its config).

A Mid-360 or Mid-360S pushes its state to the PC by itself (Livox's protocol,
command 0x0102, to the "push message" port of the driver's config). The SDK hands
it over as JSON; its key `core_temp` (0x8007) is in 0.01 degrees Celsius. The
driver registers the SDK's status callback (`SetLivoxLidarInfoCallback`), keeps
each temperature, and publishes it from the thread that publishes the IMU. Livox
does not say how often the state is pushed: once a second on a Mid-360S
(Parrot-20, 15 Dec 2026). ROS 2 only.

There is no IMU temperature: the LiDAR's IMU packets hold the gyroscope and the
accelerometer only. The core temperature is the nearest to it (vitomSLAM's
`imu.accel_bias_temp_slope` corrects the accelerometer's bias by it).

Until 21 Dec 2026 this was a patch in vitomGUI (`contracts/livox/temperature.patch`).

### A Mid-360's own calibration: `mid360_unit_path`, `/lidar_calibration`

lidar_calib fits one Mid-360's field of sensor errors against a TLS
(`lidar_calib.py mid360 fit`): its elevation, azimuth and range errors by
azimuth sector, elevation band, sweep direction, laser line, range and
reflectivity, 338 values, and, since 23 Dec 2026, a second set shared by the
LiDAR's 4 lines, its common terms. It was applied afterwards, to a recording
(`mid360 apply`). With `mid360_unit_path` in a LiDAR's entry of `lidar_configs`,
the driver applies that LiDAR's field to every point before it publishes the
cloud, as motiv-ncb's Hesai driver does for an XT-32 (`xt32_unit_path`):

```json
"lidar_configs" : [
  {
    "ip" : "192.168.1.12",
    "pcl_data_type" : 1,
    "pattern_mode" : 0,
    "extrinsic_parameter" : {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "x": 0, "y": 0, "z": 0},
    "mid360_unit_path" : "/path/to/mid360_unit_20.json"
  }
]
```

Empty or missing, the cloud is as the LiDAR gives it, as before. vitomGUI writes
the file and the setting at every launch, from `sensors.lidar.params.mid360_unit`
of the scanner's unit file.

| Topic | Type | What |
|---|---|---|
| `/lidar_points` | as before | With a unit file: `x`, `y`, `z` of every point from `rmin_m` to `rmax_m` of the file (0.3 to 25 m) corrected; with a file of format 2 that has common terms, those go on every point from their own `rmin_m` on (0.05 m), at any range. Nothing else of a point changes, and no point is added or left out |
| `/lidar_calibration` | `std_msgs/String` | Which calibration the cloud has, as JSON, once a second while clouds are published. ROS 2 only |

`/lidar_calibration` of a cloud corrected with a file of format 1, of one corrected
with a file of format 2 that has common terms, then of a raw one:

```json
{"applied":true,"lidar_serial":"ARMCP140030614","format":"lidar_calib/mid360-unit/1",
 "unit":{"serial":"20","label":"parrot-20"},
 "field":{"created":"2026-12-12 11:39","source_sha256":"41e4dc0c…"}}
{"applied":true,"lidar_serial":"ARMCP140030614","format":"lidar_calib/mid360-unit/2",
 "unit":{"serial":"20","label":"parrot-20"},
 "field":{"created":"2026-12-12 11:39","source_sha256":"41e4dc0c…",
          "common":{"created":"2026-12-23 01:10","source_sha256":"04cbccc3…","knots":18}}}
{"applied":false,"lidar_serial":"ARMCP140030614"}
```

`lidar_serial` is what the LiDAR itself reports; the rest is the unit file's own:
`field.source_sha256` is the checksum of lidar_calib's field file the values came
from, and `field.common` says the same of the common terms (and
`field.angular_rmax_m`, when the file has one). A recording of the topic so says
which cloud it holds.

**The cloud is `mid360 apply`'s.** `src/mid360_unit/mid360_field.hpp` follows
lidar_calib's Python operation by operation (`lcal/mid360/field.py`, `cmd_apply`
in `lcal/mid360/cli.py`), so the driver publishes the numbers the tool writes, to
the last bit. That holds only without fused multiply-add and without
`-ffast-math`: `CMakeLists.txt` builds `mid360_unit.cpp` with
`-ffp-contract=off`, and the header refuses to compile with `-ffast-math`. The
correction takes 3 to 8 ms a cloud (20 000 points, 10 clouds a second) on a
desktop PC, by how busy the PC is; the common terms of a format 2 file are about
half a millisecond of it.

**The driver refuses rather than publish a cloud it is not sure of.** A recording
with a calibration in its metadata must have that calibration in its points.

| When | What stops it | What happens |
|---|---|---|
| At start, before anything is sent to the LiDAR | The unit file cannot be read, is of another format or of another model's grid, holds a value no unit can have (an angle above 0.02 rad, a range above 0.3 m), or is of format 1 with a key of format 2 | The driver says why and exits |
| | Settings that change the points before the field: `extrinsic_parameter` not all zero, `pcl_data_type` not 1, `pattern_mode` not 0 | The same |
| When the LiDAR answers | It is no Mid-360 or Mid-360S, or reports another serial number than the file's `unit.lidar_serial` | The driver sets nothing on it, says both serial numbers and exits |
| While it runs | The state the LiDAR pushes names another serial number: another LiDAR at the same address | The same |

A launch that starts an exited driver again (vitomGUI's does, every 2 s) repeats
the reason in its log until the unit file or the LiDAR is the right one; no cloud
is published meanwhile. With `publish_freq` other than 10 the driver only warns:
a point's sweep direction is found within its own cloud, and the field was fitted
on clouds of 100 ms.

**The unit file** is JSON, format `lidar_calib/mid360-unit/1` or
`lidar_calib/mid360-unit/2`, laid out after lidar_calib's XT-32 unit files
(`lidar_calib.py mid360 export` writes it):

| Key | What |
|---|---|
| `format` | `lidar_calib/mid360-unit/1`, or `lidar_calib/mid360-unit/2` for a file with any of the two keys marked "format 2" below |
| `unit.serial`, `unit.label` | The scanner's serial number and name, as text: what `/lidar_calibration` says |
| `unit.lidar_serial` | The serial number the LiDAR itself reports. The driver publishes no cloud of another LiDAR |
| `field.created`, `field.source_sha256` | When the field was fitted, and the checksum of lidar_calib's field file, as text |
| `field.grid` | The model's grid: `az_sectors`, `elevation_bands_deg`, `ri_range_knots_m`, `ri_intensity_knots`, `period_s`, `branch_window_s`. It must be the grid compiled into the driver (`mid360_field.hpp`) |
| `field.values` | `br_el`, `br_az` (96 values each), `ln_el` (32), `ln_az`, `ln_rho` (4 each), `ln_h` (16), `ri` (90): radians, and metres for `ln_rho` and `ri` |
| `field.apply` | `rmin_m`, `rmax_m`: a point nearer or farther is left as it is; `candidate_rmin_m`: the points a sweep direction is found from |
| `field.apply.angular_rmax_m` (format 2, optional) | Not below `rmax_m`: the field's elevation and azimuth terms are applied up to this range, its range terms (`ln_rho`, `ri`) only up to `rmax_m`. Without it, all of them stop at `rmax_m` |
| `field.common` (format 2, optional) | The common terms: a second correction shared by the 4 lines. `elevation_knots_deg`: 2 to 64 increasing elevations; `values`: `az0`, `el0`, `az_cos`, `az_sin`, `el_cos`, `el_sin`, one value per knot, radians; `apply`: `rmin_m` and, optionally, `rmax_m`; `created`, `source_sha256`: as text, for `/lidar_calibration` |

Anything else in it (notes, the recordings it was fitted on) is not read. A file of
format 1 that holds one of the format 2 keys is refused: read as format 1, it
would be applied without them.

The common terms are what the 7 families cannot hold: an azimuth offset that
grows with the elevation, the first azimuth harmonic common to the 4 lines, and
the elevation error inside the two upper elevation bands. At a point of azimuth `az` and elevation
`el`, already corrected by the families, the errors are

    azimuth   = az0(el) + az_cos(el) cos az + az_sin(el) sin az
    elevation = el0(el) + el_cos(el) cos az + el_sin(el) sin az

each term linear in `el` between the knots and held outside them. They are
subtracted from every point between `common.apply.rmin_m` and `rmax_m` (no upper
limit without `rmax_m`), also from the points beyond the field's own `rmax_m`.

The files: `mid360_field.hpp` is the model (no ROS, no JSON, C++14);
`mid360_field_json.hpp` reads the unit file with the driver's rapidjson;
`mid360_unit.h` and `.cpp` are the driver's side of it (`Mid360Unit`: the
settings it needs, the correction of one cloud, the text of
`/lidar_calibration`). In the driver's own files: the setting
(`parse_livox_lidar_cfg.cpp`, `comm.h`), loading the file and the refusals at
start (`lds_lidar.cpp`, `livox_ros_driver2.cpp`), the serial number checks
(`livox_lidar_callback.cpp`, `lds.cpp`), the correction and the topic
(`lddc.cpp`).

**How it was checked** (21 Dec 2026, with Parrot-20's field and recordings, on
ROS 2 Jazzy, a Release build made with the command of vitomGUI's installer):

- The driver's library against lidar_calib's Python, on four whole recordings:
  4 919 clouds, 98 292 192 points, none different in any bit.
- The driver's node against a simulated Mid-360S that speaks Livox's protocol and
  replays a recording's points (in a container without network): the published
  clouds against lidar_calib, with and without time sync, as `PointCloud2` and as
  `CustomMsg`; raw clouds unchanged; and every refusal of the table above.

Format 2 (23 Dec 2026, the same way, with Parrot-20's field and its common terms):

- The library against lidar_calib's Python on the same four recordings, with the
  file of format 2: 4 919 clouds, 98 292 192 points, none different in any bit;
  and with the file of format 1, which gives the clouds of 21 Dec.
- The node against the simulated Mid-360S: four whole recordings with the file of
  format 2, none of their 98 292 192 points different from lidar_calib; the
  checks of 21 Dec again with both files; a file whose field's angles and whose
  common terms each have their own range limits; and the refusals of a file of
  format 2 that is wrong and of one of format 1 with common terms.

The programs of those checks are not in this repository: they need lidar_calib
and recordings. At a LiDAR's first start with its unit file, look at the driver's
log, which names the file it loaded, and at `/lidar_calibration`, which must say
`"applied":true`.

# Livox ROS Driver 2

Livox ROS Driver 2 is the 2nd-generation driver package used to connect LiDAR products produced by Livox, applicable for ROS (noetic recommended) and ROS2 (foxy or humble recommended).

  **Note :**

  As a debugging tool, Livox ROS Driver is not recommended for mass production but limited to test scenarios. You should optimize the code based on the original source to meet your various needs.

## 1. Preparation

### 1.1 OS requirements

  * Ubuntu 18.04 for ROS Melodic;
  * Ubuntu 20.04 for ROS Noetic and ROS2 Foxy;
  * Ubuntu 22.04 for ROS2 Humble;
  * Ubuntu 24.04 for ROS 2 Jazzy;

  **Tips:**

  Colcon is a build tool used in ROS2.

  How to install colcon: [Colcon installation instructions](https://docs.ros.org/en/foxy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)

### 1.2 Install ROS & ROS2

For ROS Melodic installation, please refer to:
[ROS Melodic installation instructions](https://wiki.ros.org/melodic/Installation)

For ROS Noetic installation, please refer to:
[ROS Noetic installation instructions](https://wiki.ros.org/noetic/Installation)

For ROS2 Foxy installation, please refer to:
[ROS Foxy installation instructions](https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Debians.html)

For ROS2 Humble installation, please refer to:
[ROS Humble installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

For ROS2 Jazzy installation, please refer to:
[ROS Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)


Desktop-Full installation is recommend.

## 2. Build & Run Livox ROS Driver 2

### 2.1 Clone Livox ROS Driver 2 source code:

```shell
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ws_livox/src/livox_ros_driver2
```

  **Note :**

  Be sure to clone the source code in a '[work_space]/src/' folder (as shown above), otherwise compilation errors will occur due to the compilation tool restriction.

### 2.2 Build & install the Livox-SDK2

  **Note :**

  Please follow the guidance of installation in the [Livox-SDK2/README.md](https://github.com/Livox-SDK/Livox-SDK2/blob/master/README.md)

### 2.3 Build the Livox ROS Driver 2:

#### For ROS (take Noetic as an example):
```shell
source /opt/ros/noetic/setup.sh
./build.sh ROS1
```

#### For ROS2 Foxy:
```shell
source /opt/ros/foxy/setup.sh
./build.sh ROS2
```

#### For ROS2 Humble:
```shell
source /opt/ros/humble/setup.sh
./build.sh humble
```

#### For ROS2 Jazzy:

```shell
source /opt/ros/jazzy/setup.sh
./build.sh jazzy
```

### 2.4 Run Livox ROS Driver 2:

#### For ROS:

```shell
source ../../devel/setup.sh
roslaunch livox_ros_driver2 [launch file]
```

in which,  

* **livox_ros_driver2** : is the ROS package name of Livox ROS Driver 2;
* **[launch file]** : is the ROS launch file you want to use; the 'launch_ROS1' folder contains several launch samples for your reference;  

An rviz launch example for HAP LiDAR would be:

```shell
roslaunch livox_ros_driver2 rviz_HAP.launch
```

#### For ROS2:
```shell
source ../../install/setup.sh
ros2 launch livox_ros_driver2 [launch file]
```

in which,  

* **[launch file]** : is the ROS2 launch file you want to use; the 'launch_ROS2' folder contains several launch samples for your reference.

A rviz launch example for HAP LiDAR would be:

```shell
ros2 launch livox_ros_driver2 rviz_HAP_launch.py
```

## 3. Launch file and livox_ros_driver2 internal parameter configuration instructions

### 3.1 Launch file configuration instructions

Launch files of ROS are in the "ws_livox/src/livox_ros_driver2/launch_ROS1" directory and launch files of ROS2 are in the "ws_livox/src/livox_ros_driver2/launch_ROS2" directory. Different launch files have different configuration parameter values and are used in different scenarios:

| launch file name          | Description                                                  |
| ------------------------- | ------------------------------------------------------------ |
| rviz_HAP.launch   | Connect to HAP LiDAR device<br>Publish pointcloud2 format  data<br>Autoload rviz |
| msg_HAP.launch     | Connect to HAP LiDAR device<br>Publish livox customized pointcloud data|
| rviz_MID360.launch        | Connect to MID360 LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_MID360.launch          | Connect to MID360 LiDAR device<br>Publish livox customized pointcloud data |
| rviz_mixed.launch    | Connect to HAP and MID360 LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_mixed.launch      | Connect to HAP and MID360 LiDAR device<br>Publish livox customized pointcloud data |

### 3.2 Livox ros driver 2 internal main parameter configuration instructions

All internal parameters of Livox_ros_driver2 are in the launch file. Below are detailed descriptions of the three commonly used parameters :

| Parameter    | Detailed description                                         | Default |
| ------------ | ------------------------------------------------------------ | ------- |
| publish_freq | Set the frequency of point cloud publish <br>Floating-point data type, recommended values 5.0, 10.0, 20.0, 50.0, etc. The maximum publish frequency is 100.0 Hz.| 10.0    |
| multi_topic  | If the LiDAR device has an independent topic to publish pointcloud data<br>0 -- All LiDAR devices use the same topic to publish pointcloud data<br>1 -- Each LiDAR device has its own topic to publish point cloud data | 0       |
| xfer_format  | Set pointcloud format<br>0 -- Livox pointcloud2(PointXYZRTLT) pointcloud format<br>1 -- Livox customized pointcloud format<br>2 -- Standard pointcloud2 (pcl :: PointXYZI) pointcloud format in the PCL library (just for ROS) | 0       |

  **Note :**

Other parameters not mentioned in this table are not suggested to be changed unless fully understood.

&ensp;&ensp;&ensp;&ensp;***Livox_ros_driver2 pointcloud data detailed description :***

1. Livox pointcloud2 (PointXYZRTLT) point cloud format, as follows :

```c
float32 x               # X axis, unit:m
float32 y               # Y axis, unit:m
float32 z               # Z axis, unit:m
float32 intensity       # the value is reflectivity, 0.0~255.0
uint8   tag             # livox tag
uint8   line            # laser number in lidar
float64 timestamp       # Timestamp of point
```
  **Note :**

  The number of points in the frame may be different, but each point provides a timestamp.

2. Livox customized data package format, as follows :

```c
std_msgs/Header header     # ROS standard message header
uint64          timebase   # The time of first point
uint32          point_num  # Total number of pointclouds
uint8           lidar_id   # Lidar device id number
uint8[3]        rsvd       # Reserved use
CustomPoint[]   points     # Pointcloud data
```

&ensp;&ensp;&ensp;&ensp;Customized Point Cloud (CustomPoint) format in the above customized data package :

```c
uint32  offset_time     # offset time relative to the base time
float32 x               # X axis, unit:m
float32 y               # Y axis, unit:m
float32 z               # Z axis, unit:m
uint8   reflectivity    # reflectivity, 0~255
uint8   tag             # livox tag
uint8   line            # laser number in lidar
```

3. The standard pointcloud2 (pcl :: PointXYZI) format in the PCL library (only ROS can publish):

&ensp;&ensp;&ensp;&ensp;Please refer to the pcl :: PointXYZI data structure in the point_types.hpp file of the PCL library.

## 4. LiDAR config

LiDAR Configurations (such as ip, port, data type... etc.) can be set via a json-style config file. Config files for single HAP, Mid360 and mixed-LiDARs are in the "config" folder. The parameter naming *'user_config_path'* in launch files indicates such json file path.

1. Follow is a configuration example for HAP LiDAR (located in config/HAP_config.json):

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index, please don't revise this value
  },
  "HAP": {
    "device_type" : "HAP",
    "lidar_ipaddr": "",
    "lidar_net_info" : {
      "cmd_data_port": 56000,  # command port
      "push_msg_port": 0,
      "point_data_port": 57000,
      "imu_data_port": 58000,
      "log_data_port": 59000
    },
    "host_net_info" : {
      "cmd_data_ip" : "192.168.1.5",  # host ip (it can be revised)
      "cmd_data_port": 56000,
      "push_msg_ip": "",
      "push_msg_port": 0,
      "point_data_ip": "192.168.1.5",  # host ip
      "point_data_port": 57000,
      "imu_data_ip" : "192.168.1.5",  # host ip
      "imu_data_port": 58000,
      "log_data_ip" : "",
      "log_data_port": 59000
    }
  },
  "lidar_configs" : [
    {
      "ip" : "192.168.1.100",  # ip of the LiDAR you want to config
      "pcl_data_type" : 1,
      "pattern_mode" : 0,
      "blind_spot_set" : 50,
      "extrinsic_parameter" : {
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "x": 0,
        "y": 0,
        "z": 0
      }
    }
  ]
}
```

The parameter attributes in the above json file are described in the following table :

**LiDAR configuration parameter**
| Parameter                  | Type    | Description                                                  | Default         |
| :------------------------- | ------- | ------------------------------------------------------------ | --------------- |
| ip             | String  | Ip of the LiDAR you want to config | 192.168.1.100 |
| pcl_data_type             | Int | Choose the resolution of the point cloud data to send<br>1 -- Cartesian coordinate data (32 bits)<br>2 -- Cartesian coordinate data (16 bits) <br>3 --Spherical coordinate data| 1           |
| pattern_mode                | Int     | Space scan pattern<br>0 -- non-repeating scanning pattern mode<br>1 -- repeating scanning pattern mode <br>2 -- repeating scanning pattern mode (low scanning rate) | 0               |
| blind_spot_set (Only for HAP LiDAR)                 | Int     | Set blind spot<br>Range from 50 cm to 200 cm               | 50               |
| extrinsic_parameter |      | Set extrinsic parameter<br> The data types of "roll" "picth" "yaw" are float <br>  The data types of "x" "y" "z" are int<br>               |

For more infomation about the HAP config, please refer to:
[HAP Config File Description](https://github.com/Livox-SDK/Livox-SDK2/wiki/hap-config-file-description)

2. When connecting multiple LiDARs, add objects corresponding to different LiDARs to the "lidar_configs" array. Examples of mixed-LiDARs config file contents are as follows :

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index, please don't revise this value
  },
  "HAP": {
    "lidar_net_info" : {  # HAP ports, please don't revise these values
      "cmd_data_port": 56000,  # HAP command port
      "push_msg_port": 0,
      "point_data_port": 57000,
      "imu_data_port": 58000,
      "log_data_port": 59000
    },
    "host_net_info" : {
      "cmd_data_ip" : "192.168.1.5",  # host ip
      "cmd_data_port": 56000,
      "push_msg_ip": "",
      "push_msg_port": 0,
      "point_data_ip": "192.168.1.5",  # host ip
      "point_data_port": 57000,
      "imu_data_ip" : "192.168.1.5",  # host ip
      "imu_data_port": 58000,
      "log_data_ip" : "",
      "log_data_port": 59000
    }
  },
  "MID360": {
    "lidar_net_info" : {  # Mid360 ports, please don't revise these values
      "cmd_data_port": 56100,  # Mid360 command port
      "push_msg_port": 56200,
      "point_data_port": 56300,
      "imu_data_port": 56400,
      "log_data_port": 56500
    },
    "host_net_info" : {
      "cmd_data_ip" : "192.168.1.5",  # host ip
      "cmd_data_port": 56101,
      "push_msg_ip": "192.168.1.5",  # host ip
      "push_msg_port": 56201,
      "point_data_ip": "192.168.1.5",  # host ip
      "point_data_port": 56301,
      "imu_data_ip" : "192.168.1.5",  # host ip
      "imu_data_port": 56401,
      "log_data_ip" : "",
      "log_data_port": 56501
    }
  },
  "lidar_configs" : [
    {
      "ip" : "192.168.1.100",  # ip of the HAP you want to config
      "pcl_data_type" : 1,
      "pattern_mode" : 0,
      "blind_spot_set" : 50,
      "extrinsic_parameter" : {
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "x": 0,
        "y": 0,
        "z": 0
      }
    },
    {
      "ip" : "192.168.1.12",  # ip of the Mid360 you want to config
      "pcl_data_type" : 1,
      "pattern_mode" : 0,
      "extrinsic_parameter" : {
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "x": 0,
        "y": 0,
        "z": 0
      }
    }
  ]
}
```
3. when multiple nics on the host connect to multiple LiDARs, you need to add objects corresponding to different LiDARs to the lidar_configs array. Run different luanch files separately, and the following is an example of mixing lidar configuration file contents:

**MID360_config1:**
```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index，please don't revise this value
  },
    "MID360": {
        "lidar_net_info": {
            "cmd_data_port": 56100, # command port
            "push_msg_port": 56200, 
            "point_data_port": 56300,
            "imu_data_port": 56400,
            "log_data_port": 56500
        },
        "host_net_info": [
            {
                "lidar_ip": ["192.168.1.100"], # Lidar ip
                "host_ip": "192.168.1.5", # host ip
                "cmd_data_port": 56101,
                "push_msg_port": 56201,
                "point_data_port": 56301,
                "imu_data_port": 56401,
                "log_data_port": 56501
            }
        ]
    },
    "lidar_configs": [
        {
            "ip": "192.168.1.100", # ip of the LiDAR you want to config
            "pcl_data_type": 1,
            "pattern_mode": 0,
            "extrinsic_parameter": {
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "x": 0,
                "y": 0,
                "z": 0
            }
        }
    ]
}
```
**MID360_config2:**
```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index，please don't revise this value
  },
    "MID360": {
        "lidar_net_info": {
            "cmd_data_port": 56100, # command port
            "push_msg_port": 56200, 
            "point_data_port": 56300,
            "imu_data_port": 56400,
            "log_data_port": 56500
        },
        "host_net_info": [
            {
                "lidar_ip": ["192.168.2.100"], # Lidar ip
                "host_ip": "192.168.2.5", # host ip
                "cmd_data_port": 56101,
                "push_msg_port": 56201,
                "point_data_port": 56301,
                "imu_data_port": 56401,
                "log_data_port": 56501
            }
        ]
    },
    "lidar_configs": [
        {
            "ip": "192.168.2.100", # ip of the LiDAR you want to config
            "pcl_data_type": 1,
            "pattern_mode": 0,
            "extrinsic_parameter": {
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "x": 0,
                "y": 0,
                "z": 0
            }
        }
    ]
}
```
**Launch1:**
```
<launch>
    <!--user configure parameters for ros start-->
    <arg name="lvx_file_path" default="livox_test.lvx"/>
    <arg name="bd_list" default="100000000000000"/>
    <arg name="xfer_format" default="0"/>
    <arg name="multi_topic" default="1"/>
    <arg name="data_src" default="0"/>
    <arg name="publish_freq" default="10.0"/>
    <arg name="output_type" default="0"/>
    <arg name="rviz_enable" default="true"/>
    <arg name="rosbag_enable" default="false"/>
    <arg name="cmdline_arg" default="$(arg bd_list)"/>
    <arg name="msg_frame_id" default="livox_frame"/>
    <arg name="lidar_bag" default="true"/>
    <arg name="imu_bag" default="true"/>
    <!--user configure parameters for ros end--> 

    <param name="xfer_format" value="$(arg xfer_format)"/>
    <param name="multi_topic" value="$(arg multi_topic)"/>
    <param name="data_src" value="$(arg data_src)"/>
    <param name="publish_freq" type="double" value="$(arg publish_freq)"/>
    <param name="output_data_type" value="$(arg output_type)"/>
    <param name="cmdline_str" type="string" value="$(arg bd_list)"/>
    <param name="cmdline_file_path" type="string" value="$(arg lvx_file_path)"/>
    <param name="user_config_path" type="string" value="$(find livox_ros_driver2)/config/MID360_config1.json"/> # Mid360 MID360_config1 name
    <param name="frame_id" type="string" value="$(arg msg_frame_id)"/>
    <param name="enable_lidar_bag" type="bool" value="$(arg lidar_bag)"/>
    <param name="enable_imu_bag" type="bool" value="$(arg imu_bag)"/>

    <node name="livox_lidar_publisher1" pkg="livox_ros_driver2"
          type="livox_ros_driver2_node" required="true"
          output="screen" args="$(arg cmdline_arg)"/>

    <group if="$(arg rviz_enable)">
        <node name="livox_rviz" pkg="rviz" type="rviz" respawn="true"
                args="-d $(find livox_ros_driver2)/config/display_point_cloud_ROS1.rviz"/>
    </group>

    <group if="$(arg rosbag_enable)">
        <node pkg="rosbag" type="record" name="record" output="screen"
                args="-a"/>
    </group>

</launch>
```
**Launch2:**
```
<launch>
    <!--user configure parameters for ros start-->
    <arg name="lvx_file_path" default="livox_test.lvx"/>
    <arg name="bd_list" default="100000000000000"/>
    <arg name="xfer_format" default="0"/>
    <arg name="multi_topic" default="1"/>
    <arg name="data_src" default="0"/>
    <arg name="publish_freq" default="10.0"/>
    <arg name="output_type" default="0"/>
    <arg name="rviz_enable" default="true"/>
    <arg name="rosbag_enable" default="false"/>
    <arg name="cmdline_arg" default="$(arg bd_list)"/>
    <arg name="msg_frame_id" default="livox_frame"/>
    <arg name="lidar_bag" default="true"/>
    <arg name="imu_bag" default="true"/>
    <!--user configure parameters for ros end--> 

    <param name="xfer_format" value="$(arg xfer_format)"/>
    <param name="multi_topic" value="$(arg multi_topic)"/>
    <param name="data_src" value="$(arg data_src)"/>
    <param name="publish_freq" type="double" value="$(arg publish_freq)"/>
    <param name="output_data_type" value="$(arg output_type)"/>
    <param name="cmdline_str" type="string" value="$(arg bd_list)"/>
    <param name="cmdline_file_path" type="string" value="$(arg lvx_file_path)"/>
    <param name="user_config_path" type="string" value="$(find livox_ros_driver2)/config/MID360_config2.json"/> # Mid360 MID360_config2 name
    <param name="frame_id" type="string" value="$(arg msg_frame_id)"/>
    <param name="enable_lidar_bag" type="bool" value="$(arg lidar_bag)"/>
    <param name="enable_imu_bag" type="bool" value="$(arg imu_bag)"/>

    <node name="livox_lidar_publisher2" pkg="livox_ros_driver2"
          type="livox_ros_driver2_node" required="true"
          output="screen" args="$(arg cmdline_arg)"/>

    <group if="$(arg rviz_enable)">
        <node name="livox_rviz" pkg="rviz" type="rviz" respawn="true"
                args="-d $(find livox_ros_driver2)/config/display_point_cloud_ROS1.rviz"/>
    </group>

    <group if="$(arg rosbag_enable)">
        <node pkg="rosbag" type="record" name="record" output="screen"
                args="-a"/>
    </group>

</launch>

```

## 5. Supported LiDAR list

* HAP
* Mid360
* (more types are comming soon...)

## 6. FAQ

### 6.1 launch with "livox_lidar_rviz_HAP.launch" but no point cloud display on the grid?

Please check the "Global Options - Fixed Frame" field in the RViz "Display" pannel. Set the field value to "livox_frame" and check the "PointCloud2" option in the pannel.

### 6.2 launch with command "ros2 launch livox_lidar_rviz_HAP_launch.py" but cannot open shared object file "liblivox_sdk_shared.so" ?

Please add '/usr/local/lib' to the env LD_LIBRARY_PATH.

* If you want to add to current terminal:

  ```shell
  export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/usr/local/lib
  ```

* If you want to add to current user:

  ```shell
  vim ~/.bashrc
  export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/usr/local/lib
  source ~/.bashrc
  ```
